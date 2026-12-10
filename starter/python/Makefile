.PHONY: build run clean test unit
build:
	python3 -m compileall -q src
run:
	python3 src/main.py
# Your own tests in tests/ (tests/README.md): start `make run` first.
test:
	@python3 tests/run_tests.py $(TESTS)
# Offline checks of the planning math only (no runtime needed).
unit:
	@python3 tests/run_tests.py test_unit_space2d.py test_unit_cspace.py test_unit_collision.py test_unit_kinematics.py test_unit_rrt.py
clean:
	find src tests -type d -name __pycache__ -exec rm -rf {} +
