from drone_app.geometry import haversine_m


def test_same_point_is_zero_distance():
    assert haversine_m(52.0, 5.0, 52.0, 5.0) == 0.0


def test_one_degree_longitude_is_positive_distance():
    distance = haversine_m(0.0, 0.0, 0.0, 1.0)
    assert 111_000 < distance < 112_000
