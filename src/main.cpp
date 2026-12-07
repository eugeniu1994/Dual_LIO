

#include "DataHandler.hpp"

int main(int argc, char **argv)
{   
    #ifdef MP_EN
        std::cout<<"NUM_THREADS:"<<NUM_THREADS<<std::endl;
        omp_set_num_threads(NUM_THREADS);
        omp_set_dynamic(0);  // prevent OpenMP from changing thread count
    #endif
    //tbb::global_control tbb_limit(tbb::global_control::max_allowed_parallelism, NUM_THREADS);

    ros::init(argc, argv, "map_lio");
    ros::NodeHandle nh;
    std::shared_ptr<DataHandler> dh = std::make_shared<DataHandler>(nh);

    //if(dh->is_online)
    //{
    //    std::cout<<"Online mode: subscribing to topics"<<std::endl;
    //    dh->SubscribeOnline(); //read the data using the subscribers
    //}
    //else
    //{
    //    std::cout<<"Offline mode: reading from rosbag"<<std::endl;
        dh->Subscribe(); //read the data from the rosbag files
    //}

    ros::spin();
    ros::shutdown();
    return 0;
}
