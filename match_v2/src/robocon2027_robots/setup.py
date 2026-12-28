from pathlib import Path
from setuptools import setup

name = 'robocon2027_robots'
data = [('share/ament_index/resource_index/packages', ['resource/' + name]), ('share/' + name, ['package.xml'])]
for folder in ['launch', 'urdf', 'final']:
    for p in sorted(Path(folder).rglob('*')):
        if p.is_file() and '__pycache__' not in p.parts:
            data.append((str(Path('share') / name / p.parent), [str(p)]))
setup(
    name=name, version='1.0.0', packages=[name], data_files=data,
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Robocon 2027 team', maintainer_email='team@example.com',
    description='Autonomous TR and BR for ABU Robocon 2027', license='Apache-2.0',
    package_data={name: ['maps/*.npz']},
    entry_points={'console_scripts': [
        'robot_node = robocon2027_robots.robot_node:main',
        'perceive_node = robocon2027_robots.perceive_node:main',
        'referee = robocon2027_robots.referee:main',
    ]})
