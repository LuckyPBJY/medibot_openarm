from setuptools import find_packages, setup

package_name = "openarm_policy_client"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/policy_client.launch.py"]),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=True,
    maintainer="OpenArm",
    maintainer_email="openarm@enactic.ai",
    description="pi0.5 policy client for OpenArm (joint-space and EEF/IK routes)",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "policy_client_node = openarm_policy_client.policy_client_node:main",
        ],
    },
)
