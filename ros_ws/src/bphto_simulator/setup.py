"""Package the BPHTO highway simulator for ROS 2."""

import setuptools

_PACKAGE_NAME = "bphto_simulator"

setuptools.setup(
    name=_PACKAGE_NAME,
    version="0.0.0",
    packages=[_PACKAGE_NAME],
    data_files=[
        ("share/ament_index/resource_index/packages",
         [f"resource/{_PACKAGE_NAME}"]),
        (f"share/{_PACKAGE_NAME}", ["package.xml", "config.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="zack4417",
    maintainer_email="115394129+zack4417@users.noreply.github.com",
    description="BPHTO highway simulation and RViz2 visualization.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "highway_simulator = bphto_simulator.highway_simulator:main"
        ],
    },
)
