from setuptools import setup

package_name = "lab_waypoints"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Trent Wiens",
    maintainer_email="trentwiens135@gmail.com",
    description="Lab 5 — fly a path you design",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lab_waypoints = lab_waypoints.lab_waypoints:main",
        ],
    },
)
