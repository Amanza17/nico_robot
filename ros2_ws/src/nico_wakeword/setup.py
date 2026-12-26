from glob import glob
from setuptools import find_packages, setup


package_name = "nico_wakeword"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Amanza17",
    maintainer_email="a.manzanares.2023@alumnos.urjc.es",
    description="Wake-word detector node for Robot Nico.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "wakeword_node = nico_wakeword.wakeword_node:main",
        ],
    },
)
