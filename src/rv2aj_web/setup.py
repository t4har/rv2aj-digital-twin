import os
from glob import glob
from setuptools import setup

package_name = 'rv2aj_web'


def tree(src, dst):
    """data_files entries for every file under src, keeping the folder structure."""
    out = {}
    for root, _dirs, files in os.walk(src):
        for f in files:
            out.setdefault(os.path.join(dst, os.path.relpath(root, src)), []).append(os.path.join(root, f))
    return [(k.rstrip('/.'), v) for k, v in out.items()]


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ] + tree('static', 'share/' + package_name + '/static'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='t4har',
    maintainer_email='218482208+t4har@users.noreply.github.com',
    description='Watch and command the RV-2AJ digital twin from a web browser',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['web_server = rv2aj_web.app:main']},
)
