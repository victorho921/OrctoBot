from glob import glob

from setuptools import setup

package_name = 'object_finder'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.onnx')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='victor',
    maintainer_email='user@example.com',
    description='Finds objects in the camera image and places them on the map.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'object_finder = object_finder.object_finder_node:main',
        ],
    },
)
