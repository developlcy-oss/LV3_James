from setuptools import setup

package_name = 'recycle_perception_py'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='James',
    maintainer_email='developlcy@gmail.com',
    description='VLM 작업 대상 판단, 시뮬레이션 전용 색상 탐지',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vlm_verifier = recycle_perception_py.vlm_verifier_node:main',
            'sim_color_detector = recycle_perception_py.sim_color_detector_node:main',
        ],
    },
)
