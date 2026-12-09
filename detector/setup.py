from setuptools import setup

package_name = 'detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CSE180 team',
    maintainer_email='you@ucmerced.edu',
    description='YOLO person detector (CSE180 final project)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector_node = detector.detector_node:main',
        ],
    },
)
