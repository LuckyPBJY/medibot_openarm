"""Background websocket inference.

The ROS control loop stays at 30 Hz; this thread only fills a one-chunk buffer.
The WebsocketClientPolicy constructor blocks until the server is reachable, so
it must never run in the ROS executor thread.
"""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import numpy as np

from openpi_client import websocket_client_policy

from .observations import ObservationBuilder

ChunkTuple = Tuple[np.ndarray, float, int]  # actions, observation timestamp, sequence


class InferenceWorker:
    def __init__(
        self,
        *,
        host: str,
        port: int,
        obs_builder: ObservationBuilder,
        logger,
        obs_max_age_s: float = 0.5,
        reconnect_delay_s: float = 1.0,
    ) -> None:
        self._host = host
        self._port = int(port)
        self._obs_builder = obs_builder
        self._logger = logger
        self._obs_max_age_s = float(obs_max_age_s)
        self._reconnect_delay_s = float(reconnect_delay_s)

        self._cond = threading.Condition()
        self._stop = False
        self._need_chunk = False
        self._chunk: Optional[np.ndarray] = None
        self._chunk_obs_time = 0.0
        self._chunk_seq = 0
        self._consumed_seq = 0
        self._last_obs_seq = 0
        self._last_latency_s = 0.0
        self._chunk_count = 0
        self._connected = False
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------- lifecycle
    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="policy-inference", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        with self._cond:
            self._stop = True
            self._cond.notify_all()

    # -------------------------------------------------------------- requests
    def request_chunk(self) -> None:
        with self._cond:
            if self._need_chunk:
                return
            self._need_chunk = True
            self._cond.notify_all()

    def take_chunk(self) -> Optional[ChunkTuple]:
        with self._cond:
            if self._chunk is None or self._chunk_seq == self._consumed_seq:
                return None
            self._consumed_seq = self._chunk_seq
            return self._chunk, self._chunk_obs_time, self._chunk_seq

    # ------------------------------------------------------------ properties
    @property
    def last_latency_s(self) -> float:
        with self._cond:
            return self._last_latency_s

    @property
    def chunk_count(self) -> int:
        with self._cond:
            return self._chunk_count

    @property
    def connected(self) -> bool:
        with self._cond:
            return self._connected

    # ---------------------------------------------------------------- thread
    def _run(self) -> None:
        client = None
        while True:
            with self._cond:
                while not self._need_chunk and not self._stop:
                    self._cond.wait(0.2)
                if self._stop:
                    return
                need_chunk = self._need_chunk

            if not need_chunk:
                continue

            obs_tuple = self._obs_builder.wait_for_obs(
                after_seq=self._last_obs_seq,
                timeout_s=1.0,
                max_age_s=self._obs_max_age_s,
            )
            if obs_tuple is None:
                # No fresh observation yet (cameras/joints may still be starting).
                time.sleep(0.02)
                continue
            obs, obs_seq, obs_time = obs_tuple

            if client is None:
                self._logger.info(
                    "Policy inference: waiting for server at %s:%d ..."
                    % (self._host, self._port)
                )
                try:
                    client = websocket_client_policy.WebsocketClientPolicy(
                        host=self._host, port=self._port
                    )
                except Exception as exc:  # noqa: BLE001
                    self._logger.error("Policy server connection failed: %s" % exc)
                    self._sleep_before_retry()
                    continue
                with self._cond:
                    self._connected = True
                self._logger.info("Policy inference: connected to server.")

            t0 = time.monotonic()
            try:
                result = client.infer(obs)
                actions = np.asarray(result["actions"], dtype=np.float64)
            except Exception as exc:  # noqa: BLE001
                self._logger.error("Policy inference failed: %s" % exc)
                client = None
                with self._cond:
                    self._connected = False
                self._sleep_before_retry()
                continue

            latency = time.monotonic() - t0
            if actions.ndim != 2 or actions.shape[1] != 16 or actions.shape[0] < 1:
                self._logger.error(
                    "Policy returned an unexpected action shape %s; chunk discarded."
                    % (actions.shape,)
                )
                continue
            if not np.all(np.isfinite(actions)):
                self._logger.error("Policy returned NaN/Inf actions; chunk discarded.")
                continue

            with self._cond:
                self._chunk = actions
                self._chunk_obs_time = obs_time
                self._chunk_seq += 1
                self._consumed_seq = self._chunk_seq - 1  # not yet consumed by the control loop
                self._last_obs_seq = obs_seq
                self._last_latency_s = latency
                self._chunk_count += 1
                self._need_chunk = False
                self._cond.notify_all()
            timing = result.get("policy_timing") if isinstance(result, dict) else None
            self._logger.info(
                "Policy chunk #%d: %s actions, %.3fs wall%s"
                % (
                    self._chunk_count,
                    actions.shape[0],
                    latency,
                    (", policy_timing=%s" % timing) if timing else "",
                )
            )

    def _sleep_before_retry(self) -> None:
        with self._cond:
            if self._stop:
                return
            self._cond.wait(self._reconnect_delay_s)
