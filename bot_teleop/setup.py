from setuptools import find_packages, setup

package_name = 'bot_teleop'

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
    maintainer='akt',
    maintainer_email='adithyakrishnat.004@gmail.com',
    description='Keyboard teleoperation for the bot: drive and arm modes',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'teleop_keyboard = bot_teleop.teleop_keyboard:main'
        ],
    },
)
