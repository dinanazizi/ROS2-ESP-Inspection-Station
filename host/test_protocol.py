import pytest
from protocol import parse_reply

def test_valid():
    result = parse_reply("DATA,7,25.5,60.0,100", 7)
    assert result["temperature_c"] == 25.5

def test_old_id():
    assert parse_reply("DATA,6,25.5,60.0,100", 7) is None

def test_incomplete():
    assert parse_reply("DATA,7,25.5", 7) is None

@pytest.mark.parametrize("line", [
    "DATA,7,nan,60,100",
    "DATA,7,25,101,100",
    "DATA,7,25,60,6000",
    "DATA,7,broken,60,100",
    "ERROR,7,SENSOR_INVALID",
])
def test_invalid(line):
    with pytest.raises(ValueError):
        parse_reply(line, 7)
