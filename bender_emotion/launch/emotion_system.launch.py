#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        # Argumentos ajustables para el puerto del Nano y el tópico de emergencia.
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/head_ino',
            description='Puerto serial del Arduino Nano de la cabeza'
        ),
        DeclareLaunchArgument(
            'serial_baudrate',
            default_value='115200',
            description='Velocidad serial del Arduino Nano'
        ),
        DeclareLaunchArgument(
            'estop_topic',
            default_value='/bender/estop_broadcaster/pressed',
            description='Tópico std_msgs/Bool de la parada de emergencia'
        ),

        # Nodo Action Server

        # Nodo que publica emocione
        Node(
            package='bender_emotion',
            executable='emotion_publisher_node',
            name='emotion_publisher_node',
            output='screen'
        ),

        # Reenvía emociones y el estado del e-stop al firmware del Nano por serial.
        Node(
            package='bender_emotion',
            executable='emo_serial_propio',
            name='emotion_sender',
            output='screen',
            parameters=[{
                'serial_port': LaunchConfiguration('serial_port'),
                'baudrate': ParameterValue(
                    LaunchConfiguration('serial_baudrate'),
                    value_type=int
                ),
                'estop_topic': LaunchConfiguration('estop_topic')
            }]
        ),

        # Nodo publicar movimiento cuello
        Node(
            package='bender_emotion',
            executable='neck',
            name='neck_publisher',
            output='screen',
            parameters=[{
                'device_name': '/dev/cuello',
                'baudrate': 1000000
            }]
        ),
        Node(
            package='bender_emotion',  
            executable='action_server',
            name='emotion_action_server',
            output='screen',
            parameters=[{
                'use_sim_time': False
            }]
        ),
    ])
