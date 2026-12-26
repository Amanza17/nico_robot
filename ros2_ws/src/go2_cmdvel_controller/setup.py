from setuptools import find_packages, setup


package_name = "go2_cmdvel_controller"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/controller.launch.py"]),
        ("share/" + package_name + "/config", ["config/go2.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Amanza17",
    maintainer_email="a.manzanares.2023@alumnos.urjc.es",
    description="Analytic cmd_vel to joint position controller for Unitree Go2",
    license="MIT",
    entry_points={
        "console_scripts": [
            "controller = go2_cmdvel_controller.controller:main",
        ],
    },
)
