from setuptools import find_packages, setup

setup(
    name="anyplug_ui",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"anyplug_ui": ["assets/rgic_35_12/*.stl"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/anyplug_ui"]),
        ("share/anyplug_ui", ["package.xml"]),
        ("share/anyplug_ui/launch", ["launch/legacy_camera_preview.launch.py", "launch/managed_control_center.launch.py"]),
        ("share/anyplug_ui/config", ["config/all_in_one_preview.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    entry_points={"console_scripts": [
        "control_center = anyplug_ui.app:main",
        "handeye_calibration = anyplug_ui.calibration_server:main",
    ]},
)
