from glob import glob
from pathlib import Path

from setuptools import find_packages, setup
from setuptools._distutils.command.install_data import install_data

PACKAGE_NAME = "go2_fastlivo2_nav_ros"
package_dir = Path(__file__).resolve().parent
share_config = f"share/{PACKAGE_NAME}/config"
config_files = sorted(glob("config/*.json") + glob("config/*.xml") + glob("config/*.yaml"))
data_files = [
    ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
    (f"share/{PACKAGE_NAME}", ["package.xml"]),
    (f"share/{PACKAGE_NAME}/launch", sorted(glob("launch/*.launch.py"))),
]
if config_files:
    data_files.append((share_config, config_files))


class InstallCheckoutConfigs(install_data):
    def run(self):
        # Native installs copy the canonical configs from the source checkout.
        # Keeping them out of data_files avoids external paths in colcon's symlink staging.
        checkout_config = package_dir.parents[2] / "config"
        files = sorted(
            str(path) for path in checkout_config.iterdir()
            if path.suffix in {".json", ".xml", ".yaml"}
        )
        self.data_files = [*self.data_files, (share_config, files)]
        super().run()


setup(
    name=PACKAGE_NAME,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=data_files,
    cmdclass={} if config_files else {"install_data": InstallCheckoutConfigs},
    install_requires=["setuptools", "numpy"],
    zip_safe=False,
    maintainer="Go2 Stair Mapping maintainers",
    maintainer_email="ApheliosAlune9527@users.noreply.github.com",
    description="Onboard FAST-LIVO2 and Nav2 integration for the Go2 EDU.",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            f"odom_adapter = {PACKAGE_NAME}.odom_adapter_node:main",
            f"viz_cloud_throttler = {PACKAGE_NAME}.viz_cloud_throttler_node:main",
            f"go2_sport_bridge = {PACKAGE_NAME}.go2_sport_bridge_node:main",
        ],
    },
)
