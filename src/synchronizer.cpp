#include <synchronizer.h>

cSynchronizer::cSynchronizer() {
  // ROS_INFO("Initing synchronizer...");
}

void cSynchronizer::synchronizeLaserOdom(const std::vector<messageIO::odometerData> &odom_data,
                                        const std::vector<cScanMatch::csm_results> &csm_results,
                                        std::vector<cSynchronizer::sync_data> &sync_results) {

  int odom_it = 0;
  double start_t_1 = 0.0;
  double start_t_2 = 0.0;
  double end_t_1 = 0.0;
  double end_t_2 = 0.0;
  double start_v_1_l;
  double start_v_1_r;
  double start_v_2_l;
  double start_v_2_r;
  double end_v_1_l;
  double end_v_1_r;
  double end_v_2_l;
  double end_v_2_r;

  std::cout << '\n' << "Synchronizing progress:" << std::endl;
  int last_progress = -1;

  for (int i = 5; i < csm_results.size(); i++)
  {
    // Find nearly timestamp for odometer.
    for (int j = odom_it; j < odom_data.size(); j++)
    {
      if ((odom_data[j].timestamp < csm_results[i].start_t) &&
          (odom_data[j+1].timestamp > csm_results[i].start_t))
      {
        start_t_1 = odom_data[j].timestamp;
        start_t_2 = odom_data[j+1].timestamp;
        start_v_1_l = odom_data[j].v_l;
        start_v_1_r = odom_data[j].v_r;
        start_v_2_l = odom_data[j+1].v_l;
        start_v_2_r = odom_data[j+1].v_r;
        odom_it = j;
        // continue;
      }
      if ((odom_data[j].timestamp < csm_results[i].end_t) &&
          (odom_data[j+1].timestamp > csm_results[i].end_t))
      {
        end_t_1 = odom_data[j].timestamp;
        end_t_2 = odom_data[j+1].timestamp;
        end_v_1_l = odom_data[j].v_l;
        end_v_1_r = odom_data[j].v_r;
        end_v_2_l = odom_data[j+1].v_l;
        end_v_2_r = odom_data[j+1].v_r;
        odom_it = j;
        // continue;
      }
      if (odom_data[j].timestamp == csm_results[i].start_t)
      {
        start_t_1 = odom_data[j].timestamp;
        start_t_2 = odom_data[j].timestamp;
        start_v_1_l = odom_data[j].v_l;
        start_v_1_r = odom_data[j].v_r;
        start_v_2_l = odom_data[j].v_l;
        start_v_2_r = odom_data[j].v_r;
        odom_it = j;
        continue;
      }
      if (odom_data[j].timestamp == csm_results[i].end_t)
      {
        end_t_1 = odom_data[j].timestamp;
        end_t_2 = odom_data[j].timestamp;
        end_v_1_l = odom_data[j].v_l;
        end_v_1_r = odom_data[j].v_r;
        end_v_2_l = odom_data[j].v_l;
        end_v_2_r = odom_data[j].v_r;
        odom_it = j;
        continue;
      }
    }

    float alpha = (csm_results[i].start_t - start_t_1) /
        (start_t_2 - start_t_1);

    double velocity_start_l = (1 - alpha) * start_v_1_l + alpha * start_v_2_l;
    double velocity_start_r = (1 - alpha) * start_v_1_r + alpha * start_v_2_r;

    float beta = (csm_results[i].end_t - end_t_1) /
        (end_t_2 - end_t_1);

    double velocity_end_l = (1 - beta) * end_v_1_l + beta * end_v_2_l;
    double velocity_end_r = (1 - beta) * end_v_1_r + beta * end_v_2_r;

    const int progress = ((i - 4) * 100 + csm_results.size() - 6) /
        (csm_results.size() - 5);
    if (progress != last_progress) {
      std::cout << "Synchronizing progress: " << progress << "% (" << (i - 4)
                << "/" << (csm_results.size() - 5) << ")" << std::endl;
      last_progress = progress;
    }

    sync_data single_sync_data;
    single_sync_data.T = csm_results[i].T;
    single_sync_data.velocity_left = (velocity_start_l + velocity_end_l) / 2;
    single_sync_data.velocity_right = (velocity_start_r + velocity_end_r) / 2;
    single_sync_data.scan_match_results[0] = csm_results[i].scan_match_results[0];
    single_sync_data.scan_match_results[1] = csm_results[i].scan_match_results[1];
    single_sync_data.scan_match_results[2] = csm_results[i].scan_match_results[2];

    if(std::isnan(single_sync_data.velocity_left) || std::isnan(single_sync_data.velocity_right))
    {
      continue;
    }
    else sync_results.push_back(single_sync_data);

    start_t_1 = end_t_1;
    start_t_2 = end_t_2;
    start_v_1_l = end_v_1_l;
    start_v_1_r = end_v_1_r;
    start_v_2_l = end_v_2_l;
    start_v_2_r = end_v_2_r;

  }
  std::cout << std::endl;

  return;
}
