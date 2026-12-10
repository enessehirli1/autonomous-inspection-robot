import os
from glob import glob
from setuptools import setup

package_name = 'landerpi_description'


def recursive_data_files(src_dir):
    """
    Bir klasörü recursive dolaşır, her alt klasördeki dosyaları
    data_files formatında (install_path, [file_list]) tuple'ları olarak döner.

    AWS warehouse modelleri gibi nested yapılar için (model.sdf + meshes/ + materials/)
    tüm hiyerarşiyi share/<package>/<src_dir>/... altına aynen install eder.
    """
    paths = []
    for (path, _, filenames) in os.walk(src_dir):
        if not filenames:
            continue
        install_path = os.path.join('share', package_name, path)
        file_list = [os.path.join(path, f) for f in filenames]
        paths.append((install_path, file_list))
    return paths


setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.*'))),
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.*'))),
        (os.path.join('share', package_name, 'behavior_trees'), glob(os.path.join('behavior_trees', '*.xml'))),
        (os.path.join('share', package_name, 'meshes/acker'), glob(os.path.join('meshes/acker', '*.*'))),
        (os.path.join('share', package_name, 'meshes/mecanum'), glob(os.path.join('meshes/mecanum', '*.*'))),
        (os.path.join('share', package_name, 'meshes/tank'), glob(os.path.join('meshes/tank', '*.*'))),
        (os.path.join('share', package_name, 'meshes/gripper'), glob(os.path.join('meshes/gripper', '*.*'))),
        (os.path.join('share', package_name, 'meshes/arm'), glob(os.path.join('meshes/arm', '*.*'))),
        (os.path.join('share', package_name, 'meshes/mecanum_old'), glob(os.path.join('meshes/mecanum_old', '*.*'))),
    ] + recursive_data_files('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_node = landerpi_description.patrol_node:main',
            'actor_collision_publisher = landerpi_description.actor_collision_publisher:main',
            'patrol_node_inspection_only = landerpi_description.patrol_node_inspection_only:main',
            'yolo_detector_node = landerpi_description.yolo_detector_node:main',
        ],
    },
)
