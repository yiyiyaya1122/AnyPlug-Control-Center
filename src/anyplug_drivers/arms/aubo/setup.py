from setuptools import find_packages, setup

setup(name="aubo_driver", version="0.1.0", packages=find_packages(exclude=["test"]),
      data_files=[("share/ament_index/resource_index/packages", ["resource/aubo_driver"]),
                  ("share/aubo_driver", ["package.xml", "README.md"]),
                  ("share/aubo_driver/launch", ["launch/aubo.launch.py"])],
      install_requires=["setuptools"], zip_safe=False,
      entry_points={"console_scripts": ["driver = aubo_driver.node:main"]})
