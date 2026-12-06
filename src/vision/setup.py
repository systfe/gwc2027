from glob import glob
import os

from setuptools import find_packages, setup

package_name = "vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="gwc2027",
    maintainer_email="gwc2027@example.com",
    description="gwc2027 camera and YOLO visual detection package.",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "detector_node = vision.detector_node:main",
        ],
    },
)
