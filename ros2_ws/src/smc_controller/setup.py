from glob import glob
from setuptools import setup

pkg = 'smc_controller'
setup(
    name=pkg,
    version='0.1.0',
    packages=[pkg],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + pkg]),
        ('share/' + pkg, ['package.xml']),
        ('share/' + pkg + '/config', glob('config/*.yaml')),
        ('share/' + pkg + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['smc_node = smc_controller.smc_node:main', 'smc_nav = smc_controller.nav_node:main', 'smc_track = smc_controller.track_node:main']},
)
