from setuptools import setup

package = "robocon_local_navigation"

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    maintainer="Robocon Team",
    maintainer_email="team@example.invalid",
    description="Map-free single-point navigation for a mecanum chassis.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "goal_navigator = robocon_local_navigation.goal_navigator:main",
    ]},
)
