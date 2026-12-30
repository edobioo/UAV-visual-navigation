#ifndef CAMERA_HPP
#define CAMERA_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "dataset.hpp" 

class Camera
{
   private:
      // Parameters
      // Optical parameters
      int p_res_x, p_res_y; // resolution
      double p_px_height, p_px_width;
      double p_f0;
      double p_fx, p_fy;
      int p_gamma;
      double p_u0, p_v0;
      double p_HFOV, p_VFOV;
      double p_img_height, p_img_width;
      Eigen::Matrix4d p_K; // extrinsic camera matrix
      Eigen::Matrix4d p_K_inv;
      // Mouting point in body frame
      Eigen::Vector3d p_cam_pos_body;
      // Mounting matrix wrt body frame
      Eigen::Matrix3d p_R_body_cam;
     
      // Cyclic members
      // Vectors and rotations
      Eigen::Vector2d m_enu_origin_orthoimg; // ENU origin in reference map
      Eigen::Vector3d m_cam_pos_enu;
      Eigen::Matrix3d m_R_enu_cam;

      // Inverse homogeneous matrix
      Eigen::Matrix4d m_T_enu_cam_inv;

      // OpenCV objects
      cv::Mat m_img_plane;
      cv::Mat m_map_x, m_map_y;

      // Dataset (reference orthoimage)
      Dataset* m_ds = nullptr;

   public:
      // Constructor
      Camera(void);

      // Methods
      void init(Dataset* ds,
                const Eigen::Vector2d& enu_origin_orthoimg);

      cv::Mat capture(const Eigen::Vector3d& body_pos_enu, 
                      const Eigen::Quaterniond& q_enu_body);


};

#endif // CAMERA_HPP
