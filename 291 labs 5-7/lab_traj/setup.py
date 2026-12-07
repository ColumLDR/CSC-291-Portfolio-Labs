from setuptools import setup

package_name = "lab_traj"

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
    description="Lab 6 — cubic polynomial trajectories in 3D",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lab_traj = lab_traj.lab_traj:main",
        ],
    },
)
