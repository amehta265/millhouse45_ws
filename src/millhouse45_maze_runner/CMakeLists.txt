cmake_minimum_required(VERSION 3.8)
project(millhouse45_maze_runner)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)        # <-- ament_cmake_python

# Python nodes (installed where `ros2 run` looks for them).
# sign_features.py and knn.py are not nodes (our Lab 6 classifier), but they have to sit next to them
# so `from knn import ...` works.
install(PROGRAMS
  scripts/sign_features.py
  scripts/knn.py
  scripts/maze_runner.py
  scripts/view_sign.py
  DESTINATION lib/${PROJECT_NAME}
)

# Launch file + the trained Lab 6 KNN model
install(DIRECTORY launch model
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
