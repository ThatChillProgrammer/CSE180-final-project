from setuptools import setup

setup(
    name='detector',
    version='0.1.0',
    packages=['detector'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/detector']),
        ('share/detector', ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='Ivan Sandoval',
    maintainer_email='ivan.sandoval@example.com',
    description='YOLO person detection for the CSE180 warehouse search.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['person_detector = detector.detector_node:main']},
)
