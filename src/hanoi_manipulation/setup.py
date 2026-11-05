from setuptools import find_packages, setup

package_name = 'hanoi_manipulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	('share/' + package_name + '/meshes', ['meshes/disk_1.stl']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='velissariosvvs',
    maintainer_email='vissarion_stravomitis@outlook.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
	    'add_table = hanoi_manipulation.add_table:main',
	    'attach_disk = hanoi_manipulation.attach_disk:main',
	    'detach_disk = hanoi_manipulation.detach_disk:main',
	    'move_above_disk = hanoi_manipulation.move_above_disk:main',
	    'hanoi_solver = hanoi_manipulation.hanoi_solver:main',
	    'hanoi_executor = hanoi_manipulation.hanoi_executor:main',
            'workspace_test = hanoi_manipulation.workspace_test:main',
        ],
    },
)
