#include "camera.hpp"

#include <opencv2/imgproc.hpp>

#include <iostream>
#include <cmath>
#define USE_MATH_DEFINES_

// Constructor
Camera::Camera(void)
{
   // Optical parameters (SI units)
   // Resolution
   p_res_x = 1280; // pixel
   p_res_y = 720; // pixel

   // Focal length
   p_f0 = 4e-3; // m
   
   // Shear coefficient
   p_gamma = 0.; // pixel
   
   // Optical center offset
   p_u0 = (p_res_x - 1.) / 2.; // pixel, float
   p_v0 = (p_res_y - 1.) / 2.; // pixel, float
   
   // FOV angles
   p_VFOV = 43.0 * (M_PI / 180.); // rad
   p_HFOV = 70.0 * (M_PI / 180.); // rad
   
   // Image plane dimensions
   p_img_height = 2. * p_f0 * std::tan(p_VFOV / 2.); // m
   p_img_width = 2. * p_f0 * std::tan(p_HFOV / 2.); // m
   
   // Pixel dimensions (square)
   p_px_height = std::sqrt((p_img_height * p_img_width) / 
                           (p_res_x * p_res_y)); // m
   p_px_width = p_px_height; // m
   
   // Normalised focal lengths 
   p_fx = p_f0 / p_px_width; // pixel
   p_fy = p_f0 / p_px_height; // pixel

   // Extrinsic camera matrix
   p_K(0, 0) = p_fx;
   p_K(0, 1) = p_gamma;
   p_K(0, 2) = p_u0;
   p_K(0, 3) = 0.;
   p_K(1, 0) = 0.;
   p_K(1, 1) = p_fy;
   p_K(1, 2) = p_v0;
   p_K(1, 3) = 0.;
   p_K(2, 0) = 0.;
   p_K(2, 1) = 0.;
   p_K(2, 2) = 1.;
   p_K(2, 3) = 0.;
   p_K(3, 0) = 0.;
   p_K(3, 1) = 0.;
   p_K(3, 2) = 0.;
   p_K(3, 3) = 1.;
   
   p_K_inv = p_K.inverse();

   // Mounting point in body frame
   p_cam_pos_body[0] = 0.01;
   p_cam_pos_body[1] = 0.0;  
   p_cam_pos_body[2] = -0.05; 
   
   // Mounting matrix wrt body frame
   p_R_body_cam(0, 0) = 0.0;
   p_R_body_cam(0, 1) = -1.0;
   p_R_body_cam(0, 2) = 0.0;
   p_R_body_cam(1, 0) = - 1. / std::sqrt(2);
   p_R_body_cam(1, 1) = 0.0;
   p_R_body_cam(1, 2) = - 1. / std::sqrt(2);
   p_R_body_cam(2, 0) = 1. / std::sqrt(2);
   p_R_body_cam(2, 1) = 0.0;
   p_R_body_cam(2, 2) = - 1. / std::sqrt(2);
}

void Camera::init(Dataset* ds, 
                  const Eigen::Vector2d& enu_origin_orthoimg)
{
   // Initialize image plane
   m_img_plane.create(p_res_y, p_res_x, CV_8UC3);
   m_img_plane.setTo(cv::Scalar::all(0));

   // Assign reference dataset pointer
   if (ds == nullptr)
      throw std::runtime_error("Dataset pointer to camera is null!\n");

   m_ds = ds;

   // Initialize ENU frame (coordinates of reference orthoimage)
   m_enu_origin_orthoimg = enu_origin_orthoimg; 

   // Allocate map buffers to render image plane
   m_map_x.create(p_res_y, p_res_x, CV_32FC1);
   m_map_x.setTo(cv::Scalar::all(-1));
   m_map_y.create(p_res_y, p_res_x, CV_32FC1);
   m_map_y.setTo(cv::Scalar::all(-1));
}

cv::Mat Camera::capture(const Eigen::Vector3d& body_pos_enu, 
                        const Eigen::Quaterniond& q_enu_body)
{
   // Compute camera attitude wrt ENU frame
   const Eigen::Matrix3d R_enu_body = 
      q_enu_body.normalized().toRotationMatrix();
   m_R_enu_cam = p_R_body_cam * R_enu_body;

   // Compute camera position in ENU frame
   m_cam_pos_enu = 
      body_pos_enu + R_enu_body.transpose() * p_cam_pos_body;

   /* Forward warping would be:
    * R -> maps vector from world frame into camera frame (R_enu_cam)
    * t -> position of ENU frame in camera frame (enu_pos_cam)
    * T = [R, t] */

   // Inverse homogeneous matrix (4x4)
   m_T_enu_cam_inv.topLeftCorner<3, 3>() = m_R_enu_cam.transpose();
   m_T_enu_cam_inv.topRightCorner<3, 1>() = m_cam_pos_enu;
   m_T_enu_cam_inv.row(3) << 0., 0., 0., 1.;

   // Compute camera projection matrix (4x4)
   const Eigen::Matrix4d T_prod_K_inv =
      m_T_enu_cam_inv * p_K_inv;
   
   // Inverse warping
   // Iterate over image plane
   for (int v = 0; v < p_res_y; v++)
   {
      for (int u = 0; u < p_res_x; u++)
      {
         const Eigen::Vector4i coord_ip(u, v, 1, 1);

         // Inverse warping
         // Compute ray direction at unitary image depth
         const Eigen::Vector4d ref_pos_enu = 
            T_prod_K_inv * coord_ip.cast<double>();

         // Compute lambda (lambda = cam_z_w / (cam_z_w - ref_z_w))
         const double lambda = m_cam_pos_enu[2] / 
                               (m_cam_pos_enu[2] - ref_pos_enu[2]);

         // Vectorial sum to reconstruct ground position (paper reference)
         // Scale reference position with image depth
         const Eigen::Vector3d ground_pos_enu = 
            m_cam_pos_enu + lambda * (ref_pos_enu.head<3>() - m_cam_pos_enu);

         // Compute reference orthophoto cell from ENU coordinate
         const double ortho_col = 
            (ground_pos_enu[0] + m_enu_origin_orthoimg[0] - 
             m_ds->o_north_west[0]) / 
            std::abs(m_ds->o_px_width);

         const double ortho_row = 
            (m_ds->o_north_west[1] - 
             (m_enu_origin_orthoimg[1] + ground_pos_enu[1])) / 
            std::abs(m_ds->o_px_height);

         // Save float rows, cols in maps
         m_map_x.at<float>(v, u) = static_cast<float>(ortho_col);
         m_map_y.at<float>(v, u) = static_cast<float>(ortho_row);
      }
   }

   // Render image plane
   cv::remap(m_ds->o_orthoimg, m_img_plane, m_map_x, m_map_y, 
             cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar::all(0));

   return m_img_plane;
}
