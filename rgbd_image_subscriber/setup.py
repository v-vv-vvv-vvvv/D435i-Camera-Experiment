from setuptools import setup

package_name = 'rgbd_image_subscriber'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    install_requires=['setuptools', 'opencv-python', 'cv_bridge'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='RGBD Image Subscriber Node',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'image_listener = rgbd_image_subscriber.image_listener:main',
        ],
    },
    data_files=[
        ('share/ament_index/resource_index/ros2/share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/launch_rgbd.py']),
    ],
)
