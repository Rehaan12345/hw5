/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <set>
#include <utility>

Search::Search(Mothership &mothership)
    : mothership(mothership), seafloorSurvey(mothership.getRobotCount())
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  const int robotCount = mothership.getRobotCount();
  std::vector<int> lastSegment(robotCount, TETHER_LENGTH);
  for (const Location &abyss : mothership.getAbysses())
  {
    lastSegment[abyss.robot] = std::min(lastSegment[abyss.robot], abyss.segment - 1);
  }

  std::vector<int> priority(robotCount);
  std::set<std::pair<int, int>> robots;
  for (int robot = 0; robot < robotCount; ++robot)
  {
    priority[robot] = mothership.getRobotPosition(robot);
    if (priority[robot] < lastSegment[robot])
    {
      robots.insert({priority[robot], robot});
    }
  }

  while (!robots.empty())
  {
    int robot = robots.begin()->second;
    mothership.switchToRobot(robot);
    int position = mothership.getRobotPosition(robot);
    int stop = std::min(lastSegment[robot], position + 2 * SIGNAL_RANGE);

    while (position < stop)
    {
      DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, stop - position));
      position = mothership.getRobotPosition(robot);
      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, position}};
      }
      if (result.reason == DriveStopReason::DebrisFound)
      {
        seafloorSurvey.recordDebris({robot, position});
      }
    }

    int neighbors[] = {robot, (robot + robotCount - 1) % robotCount,
                       (robot + 1) % robotCount};
    for (int neighbor : neighbors)
    {
      robots.erase({priority[neighbor], neighbor});
      int neighborPosition = mothership.getRobotPosition(neighbor);
      int signal = seafloorSurvey.getSignalStrength({neighbor, neighborPosition});
      priority[neighbor] = neighborPosition - 2 * SIGNAL_RANGE * signal;
      if (neighborPosition < lastSegment[neighbor])
      {
        robots.insert({priority[neighbor], neighbor});
      }
    }
  }

  return SearchResult{false, Location{}};
}
