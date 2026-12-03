from glob import glob

from setuptools import setup

package_name = "rdk_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.yaml")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="todo",
    maintainer_email="todo@example.com",
    description="轻量仿真和导航场景测试",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_node = rdk_sim.sim_node:main",
            "run_scenario = rdk_sim.scenario:main",
            "depth_to_cloud = rdk_sim.depth_to_cloud:main",
        ],
    },
)
