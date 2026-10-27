from glob import glob

from setuptools import find_packages, setup

package_name = "weldbot_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "httpx"],
    zip_safe=True,
    maintainer="IRC2026 WeldBot",
    maintainer_email="danny20049090@gmail.com",
    description="WeldBot ROS 2 bridge: joint states, weld path/bead markers, Trigger services, NL instruction topic",
    license="Apache-2.0",
    entry_points={"console_scripts": ["bridge = weldbot_ros.bridge_node:main"]},
)
