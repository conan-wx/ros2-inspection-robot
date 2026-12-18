from setuptools import setup

setup(
    name="inspection_patrol",
    version="0.7.0",
    packages=["inspection_patrol"],
    package_data={"inspection_patrol": ["scene.json", "transfer.json", "gate.json", "junction.json"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/inspection_patrol"]),
        ("share/inspection_patrol", ["package.xml"]),
        ("share/inspection_patrol/launch", ["launch/patrol.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="conan-wx",
    maintainer_email="conan-wx@users.noreply.github.com",
    description="二维巡检与激光避障仿真",
    license="MIT",
    entry_points={
        "console_scripts": [
            "world = inspection_patrol.ros_nodes:world_main",
            "navigator = inspection_patrol.ros_nodes:navigator_main",
            "patrol_offline = inspection_patrol.core:main",
        ]
    },
)
