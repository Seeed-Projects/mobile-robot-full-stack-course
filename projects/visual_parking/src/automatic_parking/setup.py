from setuptools import find_packages, setup

setup(
    name="automatic_parking",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/automatic_parking"]),
        ("share/automatic_parking", ["package.xml"]),
        ("share/automatic_parking/launch", ["launch/static.launch.py"]),
        ("share/automatic_parking/config", ["config/jetson.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "bev_adapter = automatic_parking.adapter:main",
        "slot_detector = automatic_parking.detector:main",
        "parking_supervisor = automatic_parking.supervisor:main",
        "parking_pose = automatic_parking.onboard_pose:main",
    ]},
)
