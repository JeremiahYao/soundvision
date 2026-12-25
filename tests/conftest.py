def pytest_configure(config):
    config.addinivalue_line(
        "markers", "slow: takes minutes (every scenario, several seeds); "
        "CI runs it, `pytest -m \"not slow\"` leaves it out")
