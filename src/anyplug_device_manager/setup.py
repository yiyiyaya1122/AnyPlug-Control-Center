from setuptools import find_packages, setup

setup(
    name="anyplug_device_manager",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/anyplug_device_manager"]),
        ("share/anyplug_device_manager", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    entry_points={"console_scripts": [
        "device_manager = anyplug_device_manager.node:main",
        "aubo_readonly = anyplug_device_manager.aubo_readonly:main",
    ]},
)
