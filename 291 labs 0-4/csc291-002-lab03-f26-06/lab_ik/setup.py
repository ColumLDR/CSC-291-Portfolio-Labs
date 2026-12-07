from setuptools import find_packages, setup

package_name = 'lab_ik'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='smmcleod',
    maintainer_email='smmcleod@ncsu.edu',
    description="Newton's-method numerical inverse kinematics lab for the OMX Follower.",
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nik = lab_ik.nik:main',
            'examples = lab_ik.examples:main',
            'ik_driver = lab_ik.ik_driver:main',
        ],
    },
)
