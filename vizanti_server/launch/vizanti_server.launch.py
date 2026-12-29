import launch
import launch_ros.actions

def generate_launch_description():

    #general params
    base_url = launch.substitutions.LaunchConfiguration('base_url', default='') #e.g. /vizanti
    port = launch.substitutions.LaunchConfiguration('port', default=5000)
    port_rosbridge = launch.substitutions.LaunchConfiguration('port_rosbridge', default=5001)
    flask_debug = launch.substitutions.LaunchConfiguration('flask_debug', default=False)
    default_widget_config = launch.substitutions.LaunchConfiguration('default_widget_config', default='') #e.g. ~/your_custom_config.json

    tf_best_effort = launch.substitutions.LaunchConfiguration('tf_best_effort', default='false')

    stream_jpeg_quality = launch.substitutions.LaunchConfiguration('stream_jpeg_quality', default='80')
    stream_webrtc_crf = launch.substitutions.LaunchConfiguration('stream_webrtc_crf', default='26')
    stream_debug = launch.substitutions.LaunchConfiguration('stream_debug', default='false')

    #rosbridge internal params
    send_action_goals_in_new_thread = launch.substitutions.LaunchConfiguration('send_action_goals_in_new_thread', default='true')
    call_services_in_new_thread = launch.substitutions.LaunchConfiguration('call_services_in_new_thread', default='true')
    retry_startup_delay = launch.substitutions.LaunchConfiguration('retry_startup_delay', default='10.0')
    fragment_timeout = launch.substitutions.LaunchConfiguration('fragment_timeout', default='30')
    delay_between_messages = launch.substitutions.LaunchConfiguration('delay_between_messages', default='0.0')
    max_message_size = launch.substitutions.LaunchConfiguration('max_message_size', default='999999999')
    websocket_ping_interval = launch.substitutions.LaunchConfiguration('websocket_ping_interval', default='4.0')
    
    #https://github.com/RobotWebTools/rosbridge_suite/issues/831
    websocket_ping_timeout = launch.substitutions.LaunchConfiguration('websocket_ping_timeout', default='15.0')

    #https://github.com/RobotWebTools/rosbridge_suite/issues/298
    unregister_timeout = launch.substitutions.LaunchConfiguration('unregister_timeout', default='9999999.9')

    rosbridge_node = launch_ros.actions.Node(
        name='vizanti_rosbridge',
        package='rosbridge_server',
        executable='rosbridge_websocket',
        output='screen',
        parameters=[
            {'authenticate': False},
            {'port': port_rosbridge},
            {'address': '0.0.0.0'},
            {'retry_startup_delay': retry_startup_delay},
            {'fragment_timeout': fragment_timeout},
            {'delay_between_messages': delay_between_messages},
            {'max_message_size': max_message_size},
            {'unregister_timeout': unregister_timeout},
            {'use_compression': True},
            {'websocket_ping_interval': websocket_ping_interval},
            {'websocket_ping_timeout': websocket_ping_timeout},
            {'send_action_goals_in_new_thread': send_action_goals_in_new_thread},
            {'call_services_in_new_thread': call_services_in_new_thread}
        ]
    )

    rosapi_node = launch_ros.actions.Node(
        name='rosapi',
        package='rosapi',
        executable='rosapi_node'
    )

    flask_node = launch_ros.actions.Node(
        name='vizanti_flask_node',
        package='vizanti_server',
        executable='server.py',
        output='screen',
        parameters=[
            {'host': '0.0.0.0'},
            {'port': port},
            {'port_rosbridge': port_rosbridge},
            {'flask_debug': flask_debug},
            {'base_url': base_url},
            {'compression': "cbor"},
            {'default_widget_config': default_widget_config}
        ]
    )

    tf_handler_node = launch_ros.actions.Node(
        name='vizanti_tf_handler_node',
        package='vizanti_cpp',
        executable='tf_consolidator',
        output='screen',
        parameters=[
            {'tf_best_effort': tf_best_effort}
        ]
    )

    service_handler_node = launch_ros.actions.Node(
        name='vizanti_service_handler_node',
        package='vizanti_server',
        executable='service_handler.py',
        output='screen'
    )

    image_streamer_node = launch_ros.actions.Node(
        name='vizanti_image_streamer_node',
        package='vizanti_server',
        executable='image_streamer.py',
        output='screen',
        parameters=[
            {'jpeg_quality': stream_jpeg_quality},
            {'webrtc_crf': stream_webrtc_crf},
            {'debug': stream_debug}
        ]
    )

    return launch.LaunchDescription([
        rosbridge_node,
        rosapi_node,
        flask_node,
        tf_handler_node,
        service_handler_node,
        image_streamer_node
    ])

if __name__ == '__main__':
    launch.main()
