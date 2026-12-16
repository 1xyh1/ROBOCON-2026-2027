from setuptools import find_packages, setup

setup(
    name="robocon_core",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/robocon_core"]),
        ("share/robocon_core", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Robocon Team",
    maintainer_email="team@example.invalid",
    description="Shared runtime, geometry and application logic for ROBOCON 2027.",
    license="Apache-2.0",
)
