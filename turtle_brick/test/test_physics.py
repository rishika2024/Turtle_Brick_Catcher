import math
import pytest
from turtle_brick.physics import World


@pytest.fixture
def world():
    """Return a basic World instance."""
    return World(
        brick=(0.0, 0.0, 2.0),
        gravity=-9.81,
        radius=2.0,
        dt=0.1,
        height=0.5,
        theta=0.0,
        base_coordinates=[0.0, 0.0],
    )


def test_init(world):
    """Test that World initializes with correct attributes."""
    assert world.gravity == -9.81
    assert world.radius == 2.0
    assert isinstance(world.brick, tuple)


def test_get_brick(world):
    """Test get_brick returns brick position."""
    assert world.get_brick() == (0.0, 0.0, 2.0)


def test_set_brick(world):
    """Test set_brick updates brick position."""
    world.set_brick((1.0, 1.0, 1.0))
    assert world.brick == (1.0, 1.0, 1.0)


def test_drop(world):
    """Test drop moves brick down under gravity."""
    z_before = world.brick[2]
    world.drop()
    z_after = world.brick[2]
    assert z_after < z_before


def test_drop_n_slide():
    """Test drop_n_slide updates brick position."""
    w = World(
        brick=(0.0, 0.0, 0.6),
        gravity=-9.81,
        radius=1.0,
        dt=0.1,
        height=0.5,
        theta=0.2,
        base_coordinates=[0.0, 0.0],
    )
    w.drop_n_slide()
    assert isinstance(w.brick, tuple)
    assert len(w.brick) == 3
