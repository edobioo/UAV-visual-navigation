#include "display.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

WindowManager::WindowManager()
   : p_window_height(720), p_window_x(24), p_window_y(48), p_window_gap(24)
{}

WindowManager::~WindowManager()
{
   if (m_reference_shown || !m_cyclic_window.empty())
      cv::waitKey(0);
}

void WindowManager::init(const cv::Mat& img)
{
   const double aspect = static_cast<double>(img.cols) / img.rows;
   m_window_size = cv::Size(cvRound(p_window_height * aspect), p_window_height);
   m_can_position = cv::currentUIFramework() != "WAYLAND";
}

void WindowManager::open(const char* window_name, int x_offset) const
{
   cv::namedWindow(window_name, cv::WINDOW_NORMAL | cv::WINDOW_GUI_NORMAL);
   cv::resizeWindow(window_name, m_window_size.width, m_window_size.height);
   if (m_can_position)
      cv::moveWindow(window_name, p_window_x + x_offset, p_window_y);
}

void WindowManager::show_once(const cv::Mat& img,
                              const char* window_name)
{
   init(img);
   cv::Mat preview;
   cv::resize(img, preview, m_window_size, 0., 0., cv::INTER_AREA);
   open(window_name, 0);
   cv::imshow(window_name, preview);
   cv::pollKey();
   m_reference_shown = true;
}

void WindowManager::show_cyclic(const cv::Mat& img,
                                const char* window_name)
{
   if (m_window_size.empty())
      init(img);
   if (m_cyclic_window != window_name)
   {
      const int x_offset = m_reference_shown ? m_window_size.width + p_window_gap : 0;
      open(window_name, x_offset);
      m_cyclic_window = window_name;
   }
   cv::imshow(window_name, img);
   cv::pollKey();
}
