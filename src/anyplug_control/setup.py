from setuptools import find_packages, setup

package_name = "anyplug_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AnyPlug",
    maintainer_email="maintainers@example.invalid",
    description="Unified motion control and calibration/TCP store for AnyPlug Control Center.",
    license="LicenseRef-Unspecified",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "dpi_control_node = anyplug_control.dpi_control_node:main",
        ],
    },
)
