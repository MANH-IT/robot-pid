from robot_host.config import RobotConfig


def test_copy_preserves_tcp_token():
    config = RobotConfig(transport="tcp", tcp_token="copy-check-token")

    copied = config.copy()

    assert copied is not config
    assert copied.tcp_token == config.tcp_token


def test_config_repr_does_not_expose_tcp_token():
    token = "repr-check-token"
    config = RobotConfig(transport="tcp", tcp_token=token)

    assert token not in repr(config)
    assert token not in repr(config.copy())
