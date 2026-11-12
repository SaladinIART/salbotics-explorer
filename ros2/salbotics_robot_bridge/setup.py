from glob import glob

from setuptools import setup

PKG = "salbotics_robot_bridge"
setup(
    name=PKG,
    version="0.1.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml"]),
        (f"share/{PKG}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="The Salbotics robot kit as standard ROS 2 topics over its Wi-Fi link.",
    entry_points={"console_scripts": [f"bridge = {PKG}.bridge_node:main"]},
)
