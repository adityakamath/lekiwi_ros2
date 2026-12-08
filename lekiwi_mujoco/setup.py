from pathlib import Path

from setuptools import find_packages, setup

package_name = 'lekiwi_mujoco'
assets = []
for folder in ('mjcf', 'config'):
    for directory in sorted({p.parent for p in Path(folder).rglob('*') if p.is_file()}):
        assets.append(
            (
                'share/' + package_name + '/' + str(directory),
                [str(p) for p in sorted(directory.iterdir()) if p.is_file()],
            )
        )

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'requirements.txt']),
        *assets,
    ],
    install_requires=[
        'setuptools',
        'mujoco==3.13.0',
        'numpy>=1.26,<3',
        'scipy>=1.11,<2',
        'opencv-python-headless>=4.8,<4.12',
        'PyYAML>=6,<7',
        'xacro>=2.0,<3',
    ],
    zip_safe=False,
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    maintainer='Aditya Kamath (Kamath Robotics)',
    maintainer_email='adityakamath@live.com',
    description='LeKiwi MuJoCo simulation infrastructure without a ROS runtime requirement',
    entry_points={
        'console_scripts': [
            'gemini2_cloud = lekiwi_mujoco.gemini2_cloud:main',
            'gemini2_depth = lekiwi_mujoco.gemini2_depth:main',
            'tof_pointcloud = lekiwi_mujoco.tof_pointcloud:main',
            'build_mujoco_models = lekiwi_mujoco.build_mujoco_models:main',
            'mujoco_preview = lekiwi_mujoco.mujoco_preview:main',
            'benchmark_mujoco = lekiwi_mujoco.benchmark_mujoco:main',
        ]
    },
)
