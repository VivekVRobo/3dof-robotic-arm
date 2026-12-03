from tools.record_physical_experiment import _parse_observation


def test_parse_observation_accepts_finite_coordinates():
    assert _parse_observation("1.0, -2.5, 3") == (1.0, -2.5, 3.0)


def test_parse_observation_rejects_non_finite_coordinates():
    for raw in ("nan,0,0", "0,inf,0", "0,0,-inf"):
        try:
            _parse_observation(raw)
        except ValueError as exc:
            assert str(exc) == "observed coordinates must be finite numbers"
        else:
            raise AssertionError("non-finite observation was accepted")
