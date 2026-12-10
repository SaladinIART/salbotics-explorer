from glob import glob

from setuptools import setup

PKG = "salbotics_explorer_ai"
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
    description="Explorer 6 AI example (design study): an advisory detector on the Gazebo camera.",
    entry_points={"console_scripts": [f"detector = {PKG}.detector_node:main"]},
)
