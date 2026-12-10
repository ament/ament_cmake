^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ament_cmake_vendor_package
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.9.4 (2026-12-09)
------------------
* Add rosdoc2 configuration to generate CMake API docs with CMinx (`#651 <https://github.com/ament/ament_cmake/issues/651>`_)
  cminx markers are added to documentation sections of files.
  Each package with a cmake/ directory gets a rosdoc2.yaml that sets
  use_cminx, and its package.xml exports that file, so that rosdoc2
  documents the CMake functions and macros from their CMinx comments.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: R Kent James

2.9.3 (2026-10-22)
------------------
* ament_vendor: Add AMENT_VENDOR_POLICY CMake option (`#592 <https://github.com/ament/ament_cmake//issues/592>`_)
* ament_cmake_vendor_package: forward compiler launchers (`#642 <https://github.com/ament/ament_cmake//issues/642>`_)
* Use the SPDX identifier Apache-2.0 in package.xml license tags (`#634 <https://github.com/ament/ament_cmake//issues/634>`_)
* Contributors: Michael Carroll, Silvio Traversaro

2.9.2 (2026-09-03)
------------------

2.9.1 (2026-07-02)
------------------

2.9.0 (2026-05-05)
------------------

2.8.7 (2026-04-08)
------------------

2.8.6 (2026-02-23)
------------------

2.8.5 (2026-01-13)
------------------
* ament_vendor: Propagate additional variables to ExternalProject (`#593 <https://github.com/ament/ament_cmake/issues/593>`_)
* Contributors: Silvio Traversaro

2.8.4 (2025-07-01)
------------------

2.8.3 (2025-06-19)
------------------

2.8.2 (2025-06-04)
------------------

2.8.1 (2025-05-20)
------------------

2.8.0 (2025-04-24)
------------------

2.7.3 (2025-04-17)
------------------

2.7.2 (2024-11-19)
------------------
* Add explicit git dependency from ament_cmake_vendor_package (`#554 <https://github.com/ament/ament_cmake/issues/554>`_)
* Contributors: Scott K Logan

2.7.1 (2024-10-03)
------------------

2.7.0 (2024-06-25)
------------------

2.6.1 (2024-06-17)
------------------

2.6.0 (2024-04-26)
------------------

2.5.0 (2024-04-16)
------------------

2.4.0 (2024-03-28)
------------------
* Add more CMake variables to pass to vendor projects (`#519 <https://github.com/ament/ament_cmake/issues/519>`_)
* Fix patch file dependencies in ament_cmake_vendor_package (`#520 <https://github.com/ament/ament_cmake/issues/520>`_)
* Update maintainer list in package.xml files (`#503 <https://github.com/ament/ament_cmake/issues/503>`_)
* Contributors: Michael Jeronimo, Scott K Logan

2.3.2 (2023-12-26)
------------------

2.3.1 (2023-11-06)
------------------

2.3.0 (2023-09-07)
------------------

2.2.2 (2023-08-21)
------------------
* Always set CMAKE_C[XX]_COMPILER for vendor packages if needed (`#476 <https://github.com/ament/ament_cmake/issues/476>`_)
* Contributors: Christophe Bedard

2.2.1 (2023-06-21)
------------------
* Switch to CMake 'braket arguments' (`#461 <https://github.com/ament/ament_cmake/issues/461>`_)
* Replace 'git' dep with 'vcstool' (`#462 <https://github.com/ament/ament_cmake/issues/462>`_)
* Contributors: Scott K Logan

2.2.0 (2023-06-07)
------------------
* Add support for specifying a patch directory in ament_vendor (`#449 <https://github.com/ament/ament_cmake/issues/449>`_)
* Contributors: Scott K Logan

2.1.0 (2023-04-26)
------------------

2.0.2 (2023-04-12)
------------------

2.0.1 (2023-04-11)
------------------

2.0.0 (2023-04-11)
------------------
* Fix the version number of ament_cmake_vendor_package.
* Add ament_cmake_vendor_package package (`#429 <https://github.com/ament/ament_cmake/issues/429>`_)
* Contributors: Chris Lalancette, Scott K Logan

1.5.3 (2023-02-13)
------------------

1.5.2 (2022-11-02)
------------------

1.5.1 (2022-09-13)
------------------

1.5.0 (2022-07-11)
------------------

1.4.0 (2022-04-29)
------------------

1.3.1 (2022-03-28)
------------------

1.3.0 (2022-02-17)
------------------

1.2.1 (2022-01-13)
------------------

1.2.0 (2021-10-29)
------------------

1.1.4 (2021-05-06)
------------------

1.1.3 (2021-03-09)
------------------

1.1.2 (2021-02-26 22:59)
------------------------

1.1.1 (2021-02-26 19:12)
------------------------

1.1.0 (2021-02-24)
------------------

1.0.4 (2021-01-25)
------------------

1.0.3 (2020-12-10)
------------------

1.0.2 (2020-12-07)
------------------

1.0.1 (2020-09-10)
------------------

1.0.0 (2020-07-22)
------------------

0.9.6 (2020-06-23)
------------------

0.9.5 (2020-06-02)
------------------

0.9.4 (2020-05-26)
------------------

0.9.3 (2020-05-19)
------------------

0.9.2 (2020-05-07)
------------------

0.9.1 (2020-04-24 15:45)
------------------------

0.9.0 (2020-04-24 12:25)
------------------------

0.8.1 (2019-10-23)
------------------

0.8.0 (2019-10-04)
------------------

0.7.3 (2019-05-29)
------------------

0.7.2 (2019-05-20)
------------------

0.7.1 (2019-05-07)
------------------

0.7.0 (2019-04-08)
------------------

0.6.0 (2018-11-13)
------------------

0.5.1 (2018-07-17)
------------------

0.5.0 (2018-06-13)
------------------

0.4.0 (2017-12-08)
------------------
