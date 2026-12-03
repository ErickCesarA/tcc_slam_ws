from setuptools import setup
setup(name='tcc_slam_uncertainty', version='0.1.0', packages=['tcc_slam_uncertainty'],
      data_files=[('share/ament_index/resource_index/packages',['resource/tcc_slam_uncertainty']),
                  ('share/tcc_slam_uncertainty',['package.xml']),
                  ('share/tcc_slam_uncertainty/config',['config/adverso.json'])],
      install_requires=['setuptools','numpy'], zip_safe=True,
      maintainer='TCC', maintainer_email='tcc@example.invalid', license='Apache-2.0',
      description='Perturbacoes sensoriais reprodutiveis',
      entry_points={'console_scripts':['sensor_uncertainty = tcc_slam_uncertainty.sensor_uncertainty:main']})
