cmake_minimum_required(VERSION 3.14)
project(small_gicp_vendor)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_vendor_package REQUIRED)

find_package(small_gicp QUIET)

# Define the URL and commit
set(GITREPO "https://github.com/koide3/small_gicp.git")
# master branch @ Wed Sep 30 07:53:44 2026 +0900
set(GITVERSION "fa0cfc983417c044b6036f71dfa448038bb9c820")

ament_vendor(small_gicp_vendor
  SATISFIED ${small_gicp_FOUND}
  VCS_URL ${GITREPO}
  VCS_VERSION ${GITVERSION}
  CMAKE_ARGS
    "-DCMAKE_CXX_FLAGS=${CMAKE_CXX_FLAGS}"
)


ament_package()
