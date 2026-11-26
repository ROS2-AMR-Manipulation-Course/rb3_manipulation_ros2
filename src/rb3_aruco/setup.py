from glob import glob

from setuptools import find_packages, setup

package_name = "rb3_aruco"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="yunboyloy",
    maintainer_email="yinchheanyun21@gmail.com",
    description="ArUco detection for the RB3 camera",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "aruco_detector = rb3_aruco.aruco_detector:main",
            "make_markers = rb3_aruco.make_markers:main",
        ],
    },
)
