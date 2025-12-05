#include "Copter.h"

#if MODE_DRAWSTAR_ENABLED

// init - initialise guided controller
bool ModeDrawStar::init(bool ignore_checks)
{
    path_num = 0;
    generate_path();
    pos_control_start();
    return true;
}

// run - runs the guided controller
// should be called at 100hz or more
void ModeDrawStar::run()
{
    if(path_num < 6){
        if(wp_nav->reached_wp_destination()){
            path_num ++;
            wp_nav->set_wp_destination(path[path_num], false);
        }
    }
    pos_control_run();
  }

// initialise position controller
void ModeDrawStar::pva_control_start()
{
    // initialise horizontal speed, acceleration
    pos_control->set_max_speed_accel_xy(wp_nav->get_default_speed_xy(), wp_nav->get_wp_acceleration());
    pos_control->set_correction_speed_accel_xy(wp_nav->get_default_speed_xy(), wp_nav->get_wp_acceleration());

    // initialize vertical speeds and acceleration
    pos_control->set_max_speed_accel_z(wp_nav->get_default_speed_down(), wp_nav->get_default_speed_up(), wp_nav->get_accel_z());
    pos_control->set_correction_speed_accel_z(wp_nav->get_default_speed_down(), wp_nav->get_default_speed_up(), wp_nav->get_accel_z());

    // initialise velocity controller
    pos_control->init_z_controller();
    pos_control->init_xy_controller();

    /////////////////copy from NFCY//////////////////
    // initialise yaw
    auto_yaw.set_mode_to_default(false);
    // initialise waypoint and spline controller
    wp_nav->wp_and_spline_init();
    // no need to check return status because terrain data is not used
    wp_nav->set_wp_destination(path[0], false);
    // initialise yaw
    auto_yaw.set_mode_to_default(false);
    /////////////////copy from NFCY//////////////////
}

void ModeDrawStar::generate_path()
{
    // float radius_cm = 1000.0f;
    float radius_cm = g2.star_radius_cm;

    wp_nav->get_wp_stopping_point(path[0]);
    path[1] = path[0] + Vector3f( 1.0f,                  0.0f,                  0.0f) * radius_cm;
    path[2] = path[0] + Vector3f(-cosf(radians(36.0f)), -sinf(radians(36.0f)),  0.0f) * radius_cm;
    path[3] = path[0] + Vector3f( sinf(radians(18.0f)),  cosf(radians(18.0f)),  0.0f) * radius_cm;
    path[4] = path[0] + Vector3f( sinf(radians(18.0f)), -cosf(radians(18.0f)),  0.0f) * radius_cm;
    path[5] = path[0] + Vector3f(-cosf(radians(36.0f)),  sinf(radians(36.0f)),  0.0f) * radius_cm;
    path[6] = path[1];
}


// initialise guided mode's position controller
void ModeDrawStar::pos_control_start()
{
    pva_control_start();
}

// pos_control_run - runs the guided position controller
// called from guided_run
void ModeDrawStar::pos_control_run()
{
    //////////////////////////copy from NFCY/////////////////////////////
    // if not auto armed or motors not enabled set throttle to zero and exit immediately
    if (!motors->armed() || !motors->get_interlock()) {
        zero_throttle_and_relax_ac();
        return;
    }
    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);    
    // run waypoint controller
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());      
    // call z-axis position controller (wpnav should have already updated it's alt target)
    pos_control->update_z_controller();
    // run position controllers
    pos_control->update_xy_controller();
    pos_control->update_z_controller();
    // call attitude controller with auto yaw
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

#endif
