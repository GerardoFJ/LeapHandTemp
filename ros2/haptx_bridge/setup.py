from glob import glob

from setuptools import setup

package_name = "haptx_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="GerardoFJ",
    maintainer_email="todo@todo.todo",
    description="The HaptX gloves on ROS 2: bridges ik_stream / ik_stream_feedback to topics.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "haptx_bridge = haptx_bridge.bridge:main",
        ],
    },
)
