#ifndef DISPLAY_HPP
#define DISPLAY_HPP

#include <opencv2/core.hpp>
#include <string>

class WindowManager
{
   private:
      const int p_window_height;
      const int p_window_x;
      const int p_window_y;
      const int p_window_gap;

      cv::Size m_window_size;
      bool m_can_position{};
      bool m_reference_shown{};
      std::string m_cyclic_window;

      void init(const cv::Mat& img);
      void open(const char* window_name, int x_offset) const;

   public:
      WindowManager();
      ~WindowManager();

      void show_once(const cv::Mat& img,
                     const char* window_name);
      void show_cyclic(const cv::Mat& img,
                       const char* window_name);
};

#endif // DISPLAY_HPP
