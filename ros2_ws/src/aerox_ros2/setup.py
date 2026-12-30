from setuptools import find_packages, setup

package_name = "aerox_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AEROX maintainers",
    maintainer_email="maintainers@example.invalid",
    description="ROS 2 Humble transport adapter for the AEROX mission contract.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "mission_contract_bridge = aerox_ros2.node:main",
            "px4_observer = aerox_ros2.px4_observer:main",
        ],
    },
)
