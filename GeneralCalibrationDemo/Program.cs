using GeneralCalibration;
using GeneralCalibration.StationSystem;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace GeneralCalibrationDemo
{
    internal class Program
    {
        static void Main(string[] args)
        {
            //设置配置文件夹
            string currentDir = System.IO.Directory.GetCurrentDirectory();
            GlobalSystem.SetConfigDir(currentDir);
            //注册日志接口
            GlobalSystem.Log += LogRecord;
            //加载系统
            StandardPickPlace stationSystem = new StandardPickPlace("station1");
            stationSystem.Load();

            //上相机分辨率：2560×1920
            //下相机分辨率：2560×1920
            //上相机中心：1280×960
            //下相机中心：1280×960
            //上相机PR标定片结果：
            //(380,60)   (1280,60)   (2180,60)
            //(380,960)  (1280,960)  (2180,960)
            //(380,1860) (1280,1860) (2180,1860)
            //PR结果旋转角度：1.1
            //旋转后的上相机PR标定片结果：
            //(397.44355725024,42.8881609307999)   (1297.27769815972,60.1658590905203)   (2197.1118390692,77.4435572502408)
            //(380.16585909052,942.722301840279)   (1280,960)                            (2179.83414090948,977.277698159721)
            //(362.8881609308,1842.55644274976)    (1262.72230184028,1859.83414090948)   (2162.55644274976,1877.1118390692)
            //轴位置：
            //(68,68)  (50,68)  (32,68)
            //(68,50)  (50,50)  (32,50)
            //(68,32)  (50,32)  (32,32)

            //PR结果旋转角度：-1.1
            //缩放比例：0.95
            //旋转后的下相机PR标定片结果：
            //(2151.25624711574,1798.42862061227)   (1296.41381325173,1814.84243386401)   (441.571379387729,1831.25624711574)
            //(2134.84243386401,943.586186748265)  (1280,960)  (425.157566135994,976.413813251735)
            //(2118.42862061227,88.7437528842596) (1263.58618674827,105.157566135994) (408.743752884259,121.571379387729)

            //下相机PR吸嘴U轴0°结果：(1288.43,953.89,45)
            //下相机PR吸嘴U轴10°结果：(1287.53591889842,950.989393753993,55)
            //下相机PR吸嘴U轴180°结果：(1320.69,940.77,225)
            //上相机对准标定片中心时的机器人坐标：(50，50)
            //吸嘴在下相机PR的机器人坐标：(88.14,75.87)

            //上相机PR目标位置：(11.11,88.88)
            //上相机PR目标结果：(1288.88,969.99,89.5)
            //下相机PR吸嘴位置：(89.14,76.87,0)
            //下相机PR吸嘴结果：(1354.56,897.33,45)

            bool ret = false;
            //设置上下相机分辨率
            int top_cam_width = 2560;
            int top_cam_height = 1920;
            int bottom_cam_width = 2560;
            int bottom_cam_height = 1920;
            stationSystem.SetCameraResolution(StandardPickPlace.EnumCam.TopCam, top_cam_width, top_cam_height);
            stationSystem.SetCameraResolution(StandardPickPlace.EnumCam.BottomCam, bottom_cam_width, bottom_cam_height);
            //注册部件
            string partName = "nozzle1";
            stationSystem.RegisterPart(partName);

            //标定过程
            List<GcPoint> top_pr_mark_result = new List<GcPoint>();
            top_pr_mark_result.Add(new GcPoint(397.44355725024, 42.8881609307999));
            top_pr_mark_result.Add(new GcPoint(1297.27769815972, 60.1658590905203));
            top_pr_mark_result.Add(new GcPoint(2197.1118390692, 77.4435572502408));
            top_pr_mark_result.Add(new GcPoint(380.16585909052, 942.722301840279));
            top_pr_mark_result.Add(new GcPoint(1280, 960));
            top_pr_mark_result.Add(new GcPoint(2179.83414090948, 977.277698159721));
            top_pr_mark_result.Add(new GcPoint(362.8881609308, 1842.55644274976));
            top_pr_mark_result.Add(new GcPoint(1262.72230184028, 1859.83414090948));
            top_pr_mark_result.Add(new GcPoint(2162.55644274976, 1877.1118390692));
            //top_pr_mark_result.Add(new GcPoint(380, 60));
            //top_pr_mark_result.Add(new GcPoint(1280, 60));
            //top_pr_mark_result.Add(new GcPoint(2180, 60));
            //top_pr_mark_result.Add(new GcPoint(380, 960));
            //top_pr_mark_result.Add(new GcPoint(1280, 960));
            //top_pr_mark_result.Add(new GcPoint(2180, 960));
            //top_pr_mark_result.Add(new GcPoint(380, 1860));
            //top_pr_mark_result.Add(new GcPoint(1280, 1860));
            //top_pr_mark_result.Add(new GcPoint(2180, 1860));
            List<GcPoint> axis_pos = new List<GcPoint>();
            axis_pos.Add(new GcPoint(68, 32));
            axis_pos.Add(new GcPoint(50, 32));
            axis_pos.Add(new GcPoint(32, 32));
            axis_pos.Add(new GcPoint(68, 50));
            axis_pos.Add(new GcPoint(50, 50));
            axis_pos.Add(new GcPoint(32, 50));
            axis_pos.Add(new GcPoint(68, 68));
            axis_pos.Add(new GcPoint(50, 68));
            axis_pos.Add(new GcPoint(32, 68));

            //矩阵数据重投影误差校验
            double threshold = 0.2;     //阈值
            ret = HomographyEstimate.Estimate(top_pr_mark_result, axis_pos, threshold, out HomographyResult homographyResult, out string errorMessage);
            Console.WriteLine($"矩阵数据重投影误差校验结果：{ret}，错误信息：{errorMessage}");
            if (homographyResult != null)
            {
                Console.WriteLine($"内点比例: {homographyResult.InlierRatio:P2}");
                Console.WriteLine($"内点掩码: " + string.Join(", ", homographyResult.InlierMask));
                Console.WriteLine($"平均重投影误差: {homographyResult.MeanReprojectionError:F4}");
                Console.WriteLine($"最大重投影误差: {homographyResult.MaxReprojectionError:F4}");
                Console.WriteLine("透视变换矩阵H:");
                for (int i = 0; i < 3; i++)
                {
                    Console.WriteLine($"{homographyResult.H[i, 0]:F4} {homographyResult.H[i, 1]:F4} {homographyResult.H[i, 2]:F4}");
                }
            }

            //上相机与机器人关系标定
            ret = stationSystem.BuildCoordTransform(StandardPickPlace.EnumCoordTrans.TopCam2Robot, top_pr_mark_result, axis_pos);

            List<GcPoint> bottom_pr_mark_result = new List<GcPoint>();
            bottom_pr_mark_result.Add(new GcPoint(2151.25624711574, 1798.42862061227));
            bottom_pr_mark_result.Add(new GcPoint(1296.41381325173, 1814.84243386401));
            bottom_pr_mark_result.Add(new GcPoint(441.571379387729, 1831.25624711574));
            bottom_pr_mark_result.Add(new GcPoint(2134.84243386401, 943.586186748265));
            bottom_pr_mark_result.Add(new GcPoint(1280, 960));
            bottom_pr_mark_result.Add(new GcPoint(425.157566135994, 976.413813251735));
            bottom_pr_mark_result.Add(new GcPoint(2118.42862061227, 88.7437528842596));
            bottom_pr_mark_result.Add(new GcPoint(1263.58618674827, 105.157566135994));
            bottom_pr_mark_result.Add(new GcPoint(408.743752884259, 121.571379387729));
            //bottom_pr_mark_result.Add(new GcPoint(2180, 1860));
            //bottom_pr_mark_result.Add(new GcPoint(1280, 1860));
            //bottom_pr_mark_result.Add(new GcPoint(380, 1860));
            //bottom_pr_mark_result.Add(new GcPoint(2180, 960));
            //bottom_pr_mark_result.Add(new GcPoint(1280, 960));
            //bottom_pr_mark_result.Add(new GcPoint(380, 960));
            //bottom_pr_mark_result.Add(new GcPoint(2180, 60));
            //bottom_pr_mark_result.Add(new GcPoint(1280, 60));
            //bottom_pr_mark_result.Add(new GcPoint(380, 60));
            //下相机与上相机关系标定
            ret = stationSystem.BuildCoordTransform(StandardPickPlace.EnumCoordTrans.BottomCam2TopCam, bottom_pr_mark_result, top_pr_mark_result);

            GcPrResult bottom_pr_result_0 = new GcPrResult(1288.43, 953.89, 45);
            GcPrResult bottom_pr_result_10 = new GcPrResult(1287.53591889842, 950.989393753993, 55);
            GcPrResult bottom_pr_result_180 = new GcPrResult(1320.69, 940.77, 225);
            GcPoint rbtTop2MarkCen = new GcPoint(50, 50);
            GcPoint rbtPart = new GcPoint(88.14, 75.87);
            //标定上相机与部件的位置关系
            //ret = stationSystem.CalcDistanceFromTop2Part(partName, bottom_pr_result_0, bottom_pr_result_10, bottom_pr_result_180,
            //    rbtTop2MarkCen, rbtPart);
            ret = stationSystem.CalcDistanceFromTop2Part(partName, bottom_pr_result_0, bottom_pr_result_180,
                rbtTop2MarkCen, rbtPart);

            //位置运算
            GcPrResult topPrResult = new GcPrResult(1288.88, 969.99, 89.5);
            GcPoint rbtTopPos = new GcPoint(11.11, 88.88);
            GcPrResult bottomPrResult = new GcPrResult(1238.43, 1003.89, 45);
            GcXyuPos rbtBottomPos = new GcXyuPos(89.14, 76.87, 0);
            double upos = 100;
            ret = stationSystem.AlignPartPickPlacePosition(partName, topPrResult, rbtTopPos, out GcXyuPos finalPos1);
            ret = stationSystem.AlignPartPickPlacePosition(partName, topPrResult, rbtTopPos, upos, out GcXyuPos finalPos2);
            ret = stationSystem.AlignDutBottomPlacePosition(partName, topPrResult, rbtTopPos, bottomPrResult, rbtBottomPos, out GcXyuPos finalPos3);
            ret = stationSystem.AlignDutBottomPlacePosition(partName, topPrResult, rbtTopPos, bottomPrResult, rbtBottomPos, upos, out GcXyuPos finalPos4);
            ret = stationSystem.AlignDutBottomCcdCenPosition(partName, bottomPrResult, rbtBottomPos, out GcXyuPos finalPos5);

            //获取上相机与部件旋转中心的偏移
            ret = stationSystem.GetDistanceFromTop2Part(partName, out GcPoint distance);

            //保存配置
            stationSystem.Save();

            Console.Read();

        }

        private static void LogRecord(string title, string content)
        {
            //调用上层日志接口
        }
    }
}
