from setuptools import setup

package_name = 'r2_operator_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abraxas4',
    maintainer_email='abraxas4@example.com',
    description='R2 operator app: navigation / mapping jog mode buttons beside RViz',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'r2_operator_gui = r2_operator_gui.gui:main',
        ],
    },
)
