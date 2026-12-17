from setuptools import find_packages, setup

package_name = 'workmate_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='firefly',
    maintainer_email='firefly@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'audio_stream = workmate_control.audio_pub:main',
            'robot_bridge = workmate_control.bridge:main', # 如果 bridge.py 里有 main 函数
            'height_ctrl = workmate_control.height:main', # 如果有 main 函数
            'wakeword_node = workmate_control.wakeword_node:main', # 如果有 main 函数
            'command_record_node = workmate_control.command_recorder:main', # 如果有 main 函数
            'asr_node = workmate_control.asr_node:main', # 如果有 main 函数
            'simple_control = workmate_control.simple_control:main', # 唤醒词→追踪开关+表情
            'voice_router = workmate_control.voice_router:main', # LLM 意图路由+动作执行
            'face_id_web = workmate_control.face_id_web:main', # 人脸认领 Web 页面（待认领→输入姓名入库）
            'face_greeter = workmate_control.face_greeter:main', # 人脸出现语音问好（TTS 本地缓存）
            ],
        },
    )
