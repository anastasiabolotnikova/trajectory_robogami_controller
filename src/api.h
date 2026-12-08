#pragma once

#if defined _WIN32 || defined __CYGWIN__
#  define TrajectoryRobogamiController_DLLIMPORT __declspec(dllimport)
#  define TrajectoryRobogamiController_DLLEXPORT __declspec(dllexport)
#  define TrajectoryRobogamiController_DLLLOCAL
#else
#  if __GNUC__ >= 4
#    define TrajectoryRobogamiController_DLLIMPORT __attribute__((visibility("default")))
#    define TrajectoryRobogamiController_DLLEXPORT __attribute__((visibility("default")))
#    define TrajectoryRobogamiController_DLLLOCAL __attribute__((visibility("hidden")))
#  else
#    define TrajectoryRobogamiController_DLLIMPORT
#    define TrajectoryRobogamiController_DLLEXPORT
#    define TrajectoryRobogamiController_DLLLOCAL
#  endif
#endif

#ifdef TrajectoryRobogamiController_STATIC
#  define TrajectoryRobogamiController_DLLAPI
#  define TrajectoryRobogamiController_LOCAL
#else
#  ifdef TrajectoryRobogamiController_EXPORTS
#    define TrajectoryRobogamiController_DLLAPI TrajectoryRobogamiController_DLLEXPORT
#  else
#    define TrajectoryRobogamiController_DLLAPI TrajectoryRobogamiController_DLLIMPORT
#  endif
#  define TrajectoryRobogamiController_LOCAL TrajectoryRobogamiController_DLLLOCAL
#endif
