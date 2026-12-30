# pattern_generator.hpp

Interface for the pure-geometry pattern functions (circle, square, triangle, star, zigzag).

Keeping the maths free of ROS and MoveIt lets us unit-test and reuse it. A new pattern is added in one place.

Sizes mean: circle diameter, square/triangle side, star outer diameter, zigzag width.
