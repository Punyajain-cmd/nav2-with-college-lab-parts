from glob import glob
from setuptools import setup
p = 'uno_nav2_bringup'
setup(name=p, version='0.1.0', packages=[p],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + p]), ('share/' + p, ['package.xml']),
                  ('share/' + p + '/launch', glob('launch/*.py')), ('share/' + p + '/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='Punya Malaiya Jain', license='Apache-2.0',
      description='Bringup, Uno emulator, Nav2/EKF configs and experiment tools for the Uno Nav2 robot',
      entry_points={'console_scripts': [
          'uno_emulator = uno_nav2_bringup.uno_emulator:main',
          'umbmark = uno_nav2_bringup.umbmark:main',
          'nav_trials = uno_nav2_bringup.nav_trials:main']})
