import os
from glob import glob

from setuptools import find_packages, setup

package_name = "amiga_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="robot",
    maintainer_email="todo@todo.com",
    description="Lightweight ROS 2 bridge for the farm-ng Amiga via Feather M4 CAN.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bridge = amiga_bridge.amiga_bridge_node:main",
            "test_connection = amiga_bridge.connection_test:main",
            "monitor = amiga_bridge.host_test:main",
        ],
    },
)
