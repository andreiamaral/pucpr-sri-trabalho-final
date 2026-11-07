from setuptools import setup

setup(
    name='sri_nav2_mission', version='1.0.0', packages=['sri_nav2_mission'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/sri_nav2_mission']),
                ('share/sri_nav2_mission', ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Andrei Dal Canton do Amaral', maintainer_email='andrei@epost.com.br',
    description='Missão de quatro destinos Nav2 para Sistemas Robóticos Inteligentes.',
    license='Proprietary',
    entry_points={'console_scripts': ['mission = sri_nav2_mission.mission_node:main']},
)
