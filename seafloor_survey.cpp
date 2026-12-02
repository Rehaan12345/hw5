/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"

#include <algorithm>

SeafloorSurvey::SeafloorSurvey(int robotCount)
    : debrisLocations(robotCount)
{
}

void SeafloorSurvey::recordDebris(Location location)
{
  /* TOY APPROACH*/
  debrisLocations[location.robot].push_back(location.segment);
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  /* TOY APPROACH */
  int robotCount = debrisLocations.size();
  int robots[] = {location.robot, (location.robot + robotCount - 1) % robotCount,
                  (location.robot + 1) % robotCount};
  int signal = 0;
  for (int i = 0; i < 3; ++i)
  {
    if ((i > 0 && robots[i] == robots[0]) || (i == 2 && robots[i] == robots[1]))
    {
      continue;
    }
    const std::vector<int> &debris = debrisLocations[robots[i]];
    auto first = std::lower_bound(debris.begin(), debris.end(), location.segment - SIGNAL_RANGE);
    auto last = std::upper_bound(debris.begin(), debris.end(), location.segment + SIGNAL_RANGE);
    signal += last - first;
  }
  return signal;
}

/* EXAMPLE
bool SeafloorSurvey::hasDebris() const
{
  return !debrisLocations.empty();
}
*/