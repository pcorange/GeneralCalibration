using Newtonsoft.Json;
using OpenCvSharp;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace GeneralCalibration.StationSystem
{
    /// <summary>
    /// 硬件布局：上相机、下相机、部件若干（吸嘴/夹爪/点胶针/螺丝批头等）、龙门轴
    /// 硬件特点：上相机与所有部件位于同一套XY运动机构上
    /// </summary>
    public class StandardPickPlace : StationSystemBase
    {
        #region 存储
        [JsonProperty]
        GcPoint pTopCen;                  //像素：上相机中心
        [JsonProperty]
        GcPoint pBtmCen;                  //像素：下相机中心
        [JsonProperty]
        GcPoint point_rbtTop2MarkCen;     //物理：上相机中心对准标定片中心时的机器人坐标
        [JsonProperty]
        int angleRatio_top2btm;         //上相机PR角度与下相机PR角度补偿的系数（1/-1）
        [JsonProperty]
        int angleRatio_btm2rbt;         //部件U轴角度补偿与下相机PR角度补偿的系数（1/-1）
        [JsonProperty]
        int angleRatio_top2rbt;         //部件U轴角度补偿与上相机PR角度补偿的系数（1/-1）
        [JsonProperty]
        Dictionary<string, PartCaliData> PartCaliDataDict = new Dictionary<string, PartCaliData>();
        #endregion

        CoordTransform CoordTrans_TopCam2Robot = new CoordTransform("TopCam2Robot");
        CoordTransform CoordTrans_BottomCam2Robot = new CoordTransform("BottomCam2Robot");
        CoordTransform CoordTrans_BottomCam2TopCam = new CoordTransform("BottomCam2TopCam");

        public StandardPickPlace(string name) : base(name)
        {

        }

        /// <summary>
        /// 点位置转换
        /// </summary>
        /// <param name="transformDirection">转换方向</param>
        /// <param name="srcPoint">点位置</param>
        /// <returns></returns>
        /// <exception cref="NotImplementedException"></exception>
        public GcPoint TransformPoint(EnumTransformDirection transformDirection, GcPoint srcPoint)
        {
            bool transDir;
            CoordTransform coordTransform;
            switch (transformDirection)
            {
                case EnumTransformDirection.TopCam2Robot:
                    coordTransform = CoordTrans_TopCam2Robot;
                    transDir = true;
                    break;
                case EnumTransformDirection.BottomCam2Robot:
                    coordTransform = CoordTrans_BottomCam2Robot;
                    transDir = true;
                    break;
                case EnumTransformDirection.BottomCam2TopCam:
                    coordTransform = CoordTrans_BottomCam2TopCam;
                    transDir = true;
                    break;
                case EnumTransformDirection.TopCam2BottomCam:
                    coordTransform = CoordTrans_BottomCam2TopCam;
                    transDir = false;
                    break;
                case EnumTransformDirection.Robot2TopCam:
                    coordTransform = CoordTrans_TopCam2Robot;
                    transDir = false;
                    break;
                case EnumTransformDirection.Robot2BottomCam:
                    coordTransform = CoordTrans_BottomCam2Robot;
                    transDir = false;
                    break;
                default:
                    throw new NotImplementedException();
            }
            GcPoint point;
            if (transDir)
                point = coordTransform.PerspectiveTransform(srcPoint);
            else
                point = coordTransform.ReversePerspectiveTransform(srcPoint);
            return point;
        }

        /// <summary>
        /// 建立透视变换矩阵
        /// </summary>
        /// <param name="coordTrans">变换类型</param>
        /// <param name="srcData">源点列表</param>
        /// <param name="dstData">目标点列表</param>
        /// <returns></returns>
        /// <exception cref="NotImplementedException"></exception>
        public bool BuildCoordTransform(EnumCoordTrans coordTrans, List<GcPoint> srcData, List<GcPoint> dstData)
        {
            switch (coordTrans)
            {
                case EnumCoordTrans.TopCam2Robot:
                    CoordTrans_TopCam2Robot.GetPerspectiveTransform(srcData, dstData);
                    return true;
                case EnumCoordTrans.BottomCam2Robot:
                    CoordTrans_BottomCam2Robot.GetPerspectiveTransform(srcData, dstData);
                    return true;
                case EnumCoordTrans.BottomCam2TopCam:
                    CoordTrans_BottomCam2TopCam.GetPerspectiveTransform(srcData, dstData);
                    double angleDiff = 10;
                    double topAngle0 = ConvertBottomAngleToTop(0);
                    double topAngle10 = ConvertBottomAngleToTop(10);
                    double pixelAngleDiff = topAngle10 - topAngle0;
                    if (Math.Abs(pixelAngleDiff) > 180)
                    {
                        if (pixelAngleDiff < -180)
                            pixelAngleDiff += 360;
                        else if (pixelAngleDiff > 180)
                            pixelAngleDiff -= 360;
                    }
                    if (pixelAngleDiff / angleDiff > 0)
                        angleRatio_top2btm = 1;
                    else
                        angleRatio_top2btm = -1;
                    Log($"上相机PR角度与下相机PR角度补偿的系数:{angleRatio_top2btm}");
                    return true;
                default:
                    throw new NotImplementedException();
            }
        }

        /// <summary>
        /// 标定上相机与部件的位置关系
        /// </summary>
        /// <param name="partName">部件名</param>
        /// <param name="pixelPos0">部件在U轴0度时下相机PR结果</param>
        /// <param name="pixelPos10">部件在U轴10度时下相机PR结果</param>
        /// <param name="pixelPos180">部件在U轴180度时下相机PR结果</param>
        /// <param name="rbtTop2MarkCen">上相机中心对准标定片中心时的机器人坐标</param>
        /// <param name="rbtPart">部件在下相机PR时的机器人坐标</param>
        /// <returns></returns>
        public bool CalcDistanceFromTop2Part(string partName, GcPrResult pixelPos0, GcPrResult pixelPos10, GcPrResult pixelPos180, GcPoint rbtTop2MarkCen, GcPoint rbtPart)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                return false;
            }
            Log($"{partName}::部件在U轴0度时下相机PR结果pixelPos0:{pixelPos0}");
            Log($"{partName}::部件在U轴10度时下相机PR结果pixelPos10:{pixelPos10}");
            Log($"{partName}::部件在U轴180度时下相机PR结果pixelPos180:{pixelPos180}");
            Log($"{partName}::上相机中心对准标定片中心时的机器人坐标rbtTop2MarkCen:{rbtTop2MarkCen}");
            Log($"{partName}::部件在下相机PR时的机器人坐标rbtPart:{rbtPart}");
            //1，计算部件旋转中心在下相机的像素位置
            GcPoint point_BtmRct = new GcPoint((pixelPos0.X + pixelPos180.X) / 2, (pixelPos0.Y + pixelPos180.Y) / 2);
            Log($"{partName}::部件旋转中心在下相机的像素位置:{point_BtmRct}");
            //2，point_BotRct代入矩阵Mat_BotCam2TopCam计算部件旋转中心在上相机的像素位置
            GcPoint point_TopRct = TransformPoint(EnumTransformDirection.BottomCam2TopCam, point_BtmRct);
            Log($"{partName}::部件旋转中心在上相机的像素位置:{point_TopRct}");
            //3，pixelPos0代入矩阵Mat_BotCam2TopCam计算部件0°在上相机的像素位置
            GcPoint point_Top0 = TransformPoint(EnumTransformDirection.BottomCam2TopCam, new GcPoint(pixelPos0.X, pixelPos0.Y));
            Log($"{partName}::部件0°在上相机的像素位置:{point_Top0}");
            //4，将旋转中心在上相机的像素位置和上相机画面中心代入矩阵Mat_TopCam2Robot计算部件旋转中心与画面中心的物理偏移
            GcPoint distance_offset = CoordTrans_TopCam2Robot.GetTransformDistance(pTopCen, point_TopRct);
            Log($"{partName}::部件旋转中心与画面中心的物理偏移:{distance_offset}");
            //5，上相机中心与部件旋转中心偏移
            PartCaliDataDict[partName].Distance_Top2Part = rbtPart - rbtTop2MarkCen + distance_offset;
            Log($"{partName}::上相机中心与部件旋转中心偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //6，将旋转中心在上相机的像素位置和部件0°在上相机的像素位置代入矩阵Mat_TopCam2Robot计算对应的机器人坐标
            PartCaliDataDict[partName].Point_rbtRct = CoordTrans_TopCam2Robot.GetTransformDistance(point_TopRct, pTopCen) + rbtTop2MarkCen;
            GcPoint point_rbt0 = CoordTrans_TopCam2Robot.GetTransformDistance(point_Top0, pTopCen) + rbtTop2MarkCen;
            Log($"{partName}::旋转中心在上相机的像素位置对应的机器人坐标:{PartCaliDataDict[partName].Point_rbtRct}");
            Log($"{partName}::部件0°在上相机的像素位置对应的机器人坐标:{point_rbt0}");
            //7，计算部件旋转半径radius
            float x1 = PartCaliDataDict[partName].Point_rbtRct.X;
            float y1 = PartCaliDataDict[partName].Point_rbtRct.Y;
            float x2 = point_rbt0.X;
            float y2 = point_rbt0.Y;
            PartCaliDataDict[partName].Radius = Math.Sqrt(Math.Pow(x2 - x1, 2) + Math.Pow(y2 - y1, 2));
            Log($"{partName}::部件旋转半径radius:{PartCaliDataDict[partName].Radius}");
            //8，计算部件0°位置时对应的上相机角度，及旋转中心指向部件0°位置的物理世界坐标系角度
            PartCaliDataDict[partName].Angle_Top0 = ConvertBottomAngleToTop(pixelPos0.Angle);
            PartCaliDataDict[partName].Angle_Rct2p0 = GeneralAlgo.GetAngleByPoint(PartCaliDataDict[partName].Point_rbtRct, point_rbt0);
            Log($"{partName}::部件0°位置时对应的上相机角度:{PartCaliDataDict[partName].Angle_Top0}");
            Log($"{partName}::部件旋转中心指向部件0°位置的物理世界坐标系角度:{PartCaliDataDict[partName].Angle_Rct2p0}");
            //9，计算部件U轴角度补偿与上下相机PR角度补偿的系数
            double uPosDiff = 10;
            double pixelAngleDiff = pixelPos10.Angle - pixelPos0.Angle;
            if (Math.Abs(pixelAngleDiff) > 180)
            {
                if (pixelAngleDiff < -180)
                    pixelAngleDiff += 360;
                else if (pixelAngleDiff > 180)
                    pixelAngleDiff -= 360;
            }
            if (pixelAngleDiff / uPosDiff > 0)
                angleRatio_btm2rbt = 1;
            else
                angleRatio_btm2rbt = -1;
            Log($"{partName}::部件U轴角度补偿与下相机PR角度补偿的系数:{angleRatio_btm2rbt}");
            angleRatio_top2rbt = angleRatio_top2btm * angleRatio_btm2rbt;
            Log($"{partName}::部件U轴角度补偿与上相机PR角度补偿的系数:{angleRatio_top2rbt}");
            //10，存储其他数据
            PartCaliDataDict[partName].Point_rbtPart = rbtPart;
            point_rbtTop2MarkCen = rbtTop2MarkCen;
            return true;
        }

        /// <summary>
        /// 标定上相机与部件的位置关系
        /// </summary>
        /// <param name="partName">部件名</param>
        /// <param name="pixelPos0">部件在U轴0度时下相机PR结果</param>
        /// <param name="pixelPos180">部件在U轴180度时下相机PR结果</param>
        /// <param name="rbtTop2MarkCen">上相机中心对准标定片中心时的机器人坐标</param>
        /// <param name="rbtPart">部件在下相机PR时的机器人坐标</param>
        /// <returns></returns>
        public bool CalcDistanceFromTop2Part(string partName, GcPrResult pixelPos0, GcPrResult pixelPos180, GcPoint rbtTop2MarkCen, GcPoint rbtPart)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                return false;
            }
            Log($"{partName}::部件在U轴0度时下相机PR结果pixelPos0:{pixelPos0}");
            Log($"{partName}::部件在U轴180度时下相机PR结果pixelPos180:{pixelPos180}");
            Log($"{partName}::上相机中心对准标定片中心时的机器人坐标rbtTop2MarkCen:{rbtTop2MarkCen}");
            Log($"{partName}::部件在下相机PR时的机器人坐标rbtPart:{rbtPart}");
            //1，计算部件旋转中心在下相机的像素位置
            GcPoint point_BtmRct = new GcPoint((pixelPos0.X + pixelPos180.X) / 2, (pixelPos0.Y + pixelPos180.Y) / 2);
            Log($"{partName}::部件旋转中心在下相机的像素位置:{point_BtmRct}");
            //2，point_BotRct代入矩阵Mat_BotCam2TopCam计算部件旋转中心在上相机的像素位置
            GcPoint point_TopRct = TransformPoint(EnumTransformDirection.BottomCam2TopCam, point_BtmRct);
            Log($"{partName}::部件旋转中心在上相机的像素位置:{point_TopRct}");
            //3，pixelPos0代入矩阵Mat_BotCam2TopCam计算部件0°在上相机的像素位置
            GcPoint point_Top0 = TransformPoint(EnumTransformDirection.BottomCam2TopCam, new GcPoint(pixelPos0.X, pixelPos0.Y));
            Log($"{partName}::部件0°在上相机的像素位置:{point_Top0}");
            //4，将旋转中心在上相机的像素位置和上相机画面中心代入矩阵Mat_TopCam2Robot计算部件旋转中心与画面中心的物理偏移
            GcPoint distance_offset = CoordTrans_TopCam2Robot.GetTransformDistance(pTopCen, point_TopRct);
            Log($"{partName}::部件旋转中心与画面中心的物理偏移:{distance_offset}");
            //5，上相机中心与部件旋转中心偏移
            PartCaliDataDict[partName].Distance_Top2Part = rbtPart - rbtTop2MarkCen + distance_offset;
            Log($"{partName}::上相机中心与部件旋转中心偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //6，将旋转中心在上相机的像素位置和部件0°在上相机的像素位置代入矩阵Mat_TopCam2Robot计算对应的机器人坐标
            PartCaliDataDict[partName].Point_rbtRct = CoordTrans_TopCam2Robot.GetTransformDistance(point_TopRct, pTopCen) + rbtTop2MarkCen;
            GcPoint point_rbt0 = CoordTrans_TopCam2Robot.GetTransformDistance(point_Top0, pTopCen) + rbtTop2MarkCen;
            Log($"{partName}::旋转中心在上相机的像素位置对应的机器人坐标:{PartCaliDataDict[partName].Point_rbtRct}");
            Log($"{partName}::部件0°在上相机的像素位置对应的机器人坐标:{point_rbt0}");
            //7，计算部件旋转半径radius
            float x1 = PartCaliDataDict[partName].Point_rbtRct.X;
            float y1 = PartCaliDataDict[partName].Point_rbtRct.Y;
            float x2 = point_rbt0.X;
            float y2 = point_rbt0.Y;
            PartCaliDataDict[partName].Radius = Math.Sqrt(Math.Pow(x2 - x1, 2) + Math.Pow(y2 - y1, 2));
            Log($"{partName}::部件旋转半径radius:{PartCaliDataDict[partName].Radius}");
            //8，计算部件0°位置时对应的上相机角度，及旋转中心指向部件0°位置的物理世界坐标系角度
            PartCaliDataDict[partName].Angle_Top0 = ConvertBottomAngleToTop(pixelPos0.Angle);
            PartCaliDataDict[partName].Angle_Rct2p0 = GeneralAlgo.GetAngleByPoint(PartCaliDataDict[partName].Point_rbtRct, point_rbt0);
            Log($"{partName}::部件0°位置时对应的上相机角度:{PartCaliDataDict[partName].Angle_Top0}");
            Log($"{partName}::部件旋转中心指向部件0°位置的物理世界坐标系角度:{PartCaliDataDict[partName].Angle_Rct2p0}");
            //9，计算部件U轴角度补偿与上下相机PR角度补偿的系数
            double angleDiff = 10;
            double rbtAngle0 = ConvertTopAngleToRobot(0);
            double rbtAngle10 = ConvertTopAngleToRobot(10);
            double rbtAngleDiff = rbtAngle10 - rbtAngle0;
            if (Math.Abs(rbtAngleDiff) > 180)
            {
                if (rbtAngleDiff < -180)
                    rbtAngleDiff += 360;
                else if (rbtAngleDiff > 180)
                    rbtAngleDiff -= 360;
            }
            if (rbtAngleDiff / angleDiff > 0)
                angleRatio_top2rbt = 1;
            else
                angleRatio_top2rbt = -1;
            Log($"{partName}::部件U轴角度补偿与上相机PR角度补偿的系数:{angleRatio_top2rbt}");
            angleRatio_btm2rbt = angleRatio_top2btm * angleRatio_top2rbt;
            Log($"{partName}::部件U轴角度补偿与下相机PR角度补偿的系数:{angleRatio_btm2rbt}");
            //10，存储其他数据
            PartCaliDataDict[partName].Point_rbtPart = rbtPart;
            point_rbtTop2MarkCen = rbtTop2MarkCen;
            return true;
        }

        /// <summary>
        /// 移动部件对准产品取放料位置
        /// </summary>
        /// <param name="partName">部件名称</param>
        /// <param name="topPrResult">目标位置上相机PR结果</param>
        /// <param name="rbtPos">机器人拍照位置</param>
        /// <param name="finalPos">输出最终位置</param>
        /// <returns></returns>
        public bool AlignPartPickPlacePosition(string partName, GcPrResult topPrResult, GcPoint rbtPos, out GcXyuPos finalPos)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                finalPos = null;
                return false;
            }
            Log($"{partName}::目标位置上相机PR结果:{topPrResult}");
            Log($"{partName}::机器人拍照位置:{rbtPos}");
            Log($"{partName}::上相机与部件的偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //1,将目标位置中心和上相机画面中心代入矩阵Mat_TopCam2Robot计算目标像素与上相机画面中心的物理偏移
            GcPoint distance = CoordTrans_TopCam2Robot.GetTransformDistance(new GcPoint(topPrResult.X, topPrResult.Y), pTopCen);
            Log($"{partName}::目标像素与上相机画面中心的物理偏移:{distance}");
            //2,部件U轴位置
            double uPos = angleRatio_top2rbt * (topPrResult.Angle - PartCaliDataDict[partName].Angle_Top0);
            Log($"{partName}::目标部件U轴位置:{uPos}");
            //3,旋转中心指向部件中心的物理坐标系角度
            double angle_Rct2PartCen = uPos + PartCaliDataDict[partName].Angle_Rct2p0;
            Log($"{partName}::旋转中心指向部件中心的物理坐标系角度:{angle_Rct2PartCen}");
            //4,以旋转半径Radius和物理坐标系角度代入三角函数计算物理偏移
            GcPoint rotateOffset = GeneralAlgo.GetCirclePoint(PartCaliDataDict[partName].Radius, angle_Rct2PartCen);
            Log($"{partName}::旋转物理偏移:{rotateOffset}");
            //5,计算部件机器人位置
            GcPoint partPos = rbtPos + distance + PartCaliDataDict[partName].Distance_Top2Part - rotateOffset;
            finalPos = new GcXyuPos(partPos.X, partPos.Y, (float)uPos);
            Log($"{partName}::最终部件机器人位置:{finalPos}");
            return true;
        }

        /// <summary>
        /// 移动部件对准产品取放料位置
        /// </summary>
        /// <param name="partName">部件名称</param>
        /// <param name="topPrResult">目标位置上相机PR结果</param>
        /// <param name="rbtPos">机器人拍照位置</param>
        /// <param name="targetUPos">目标部件U轴位置</param>
        /// <param name="finalPos">输出最终位置</param>
        /// <returns></returns>
        public bool AlignPartPickPlacePosition(string partName, GcPrResult topPrResult, GcPoint rbtPos, double targetUPos, out GcXyuPos finalPos)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                finalPos = null;
                return false;
            }
            Log($"{partName}::目标位置上相机PR结果:{topPrResult}");
            Log($"{partName}::机器人拍照位置:{rbtPos}");
            Log($"{partName}::上相机与部件的偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //1,将目标位置中心和上相机画面中心代入矩阵Mat_TopCam2Robot计算目标像素与上相机画面中心的物理偏移
            GcPoint distance = CoordTrans_TopCam2Robot.GetTransformDistance(new GcPoint(topPrResult.X, topPrResult.Y), pTopCen);
            Log($"{partName}::目标像素与上相机画面中心的物理偏移:{distance}");
            //2,部件U轴位置
            double uPos = targetUPos;
            Log($"{partName}::目标部件U轴位置:{uPos}");
            //3,旋转中心指向部件中心的物理坐标系角度
            double angle_Rct2PartCen = uPos + PartCaliDataDict[partName].Angle_Rct2p0;
            Log($"{partName}::旋转中心指向部件中心的物理坐标系角度:{angle_Rct2PartCen}");
            //4,以旋转半径Radius和物理坐标系角度代入三角函数计算物理偏移
            GcPoint rotateOffset = GeneralAlgo.GetCirclePoint(PartCaliDataDict[partName].Radius, angle_Rct2PartCen);
            Log($"{partName}::旋转物理偏移:{rotateOffset}");
            //5,计算部件机器人位置
            GcPoint partPos = rbtPos + distance + PartCaliDataDict[partName].Distance_Top2Part - rotateOffset;
            finalPos = new GcXyuPos(partPos.X, partPos.Y, (float)uPos);
            Log($"{partName}::最终部件机器人位置:{finalPos}");
            return true;
        }

        /// <summary>
        /// 移动产品底部对准产品取放料位置
        /// </summary>
        /// <param name="partName">部件名称</param>
        /// <param name="topPrResult">上相机PR结果</param>
        /// <param name="rbtTopPos">上相机PR机器人位置</param>
        /// <param name="btmPrResult">下相机PR结果</param>
        /// <param name="rbtBtmPos">下相机PR机器人位置</param>
        /// <param name="finalPos">输出最终位置</param>
        /// <returns></returns>
        public bool AlignDutBottomPlacePosition(string partName, GcPrResult topPrResult, GcPoint rbtTopPos, GcPrResult btmPrResult, GcXyuPos rbtBtmPos, out GcXyuPos finalPos)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                finalPos = null;
                return false;
            }
            Log($"{partName}::目标位置上相机PR结果:{topPrResult}");
            Log($"{partName}::上相机机器人拍照位置:{rbtTopPos}");
            Log($"{partName}::下相机PR结果:{btmPrResult}");
            Log($"{partName}::下相机PR机器人位置:{rbtBtmPos}");
            Log($"{partName}::上相机与部件的偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //1,将目标位置中心和上相机画面中心代入矩阵Mat_TopCam2Robot计算目标像素与上相机画面中心的物理偏移
            GcPoint distance = CoordTrans_TopCam2Robot.GetTransformDistance(new GcPoint(topPrResult.X, topPrResult.Y), pTopCen);
            Log($"{partName}::目标像素与上相机画面中心的物理偏移:{distance}");
            //2,产品底部PR角度代入矩阵Mat_BotCam2TopCam通过向量及三角函数计算对应的上相机角度
            float topAngle = ConvertBottomAngleToTop(btmPrResult.Angle);
            Log($"{partName}::产品底部PR角度对应的上相机角度:{topAngle}");
            //3,部件U轴位置
            double uPos = angleRatio_top2rbt * (topPrResult.Angle - topAngle) + rbtBtmPos.U;
            Log($"{partName}::目标部件U轴位置:{uPos}");
            //4,当前底部PR位置的部件旋转中心
            GcPoint point_rbtRct2 = new GcPoint(rbtBtmPos.X, rbtBtmPos.Y) - PartCaliDataDict[partName].Point_rbtPart + PartCaliDataDict[partName].Point_rbtRct;
            Log($"{partName}::当前底部PR位置的部件旋转中心:{point_rbtRct2}");
            //5,底部PR结果代入矩阵Mat_BotCam2TopCam计算产品底部PR结果在上相机的像素位置
            GcPoint btm_top_result = CoordTrans_BottomCam2TopCam.PerspectiveTransform(new GcPoint(btmPrResult.X, btmPrResult.Y));
            Log($"{partName}::产品底部PR结果在上相机的像素位置:{btm_top_result}");
            //6,btm_top_result代入矩阵Mat_TopCam2Robot计算产品底部PR位置映射的机器人坐标
            GcPoint pointBtmRbt = CoordTrans_TopCam2Robot.GetTransformDistance(btm_top_result, pTopCen) + point_rbtTop2MarkCen;
            Log($"{partName}::产品底部PR位置映射的机器人坐标:{pointBtmRbt}");
            //7,通过部件旋转中心及产品底部PR位置映射的机器人坐标计算产品旋转半径Radius
            double radius = GeneralAlgo.GetDistance(point_rbtRct2, pointBtmRbt);
            Log($"{partName}::产品旋转半径Radius:{radius}");
            //8,部件旋转中心指向产品底部PR位置的物理坐标系角度
            double angle_Rct2DutCen = uPos + PartCaliDataDict[partName].Angle_Rct2p0;
            Log($"{partName}::部件旋转中心指向产品底部PR位置的物理坐标系角度:{angle_Rct2DutCen}");
            //9,以旋转半径Radius和物理坐标系角度代入三角函数计算旋转偏移
            GcPoint rotateOffset = GeneralAlgo.GetCirclePoint(radius, angle_Rct2DutCen);
            Log($"{partName}::旋转偏移:{rotateOffset}");
            //10,计算目标机器人位置
            GcPoint finalXy = rbtTopPos + distance + PartCaliDataDict[partName].Distance_Top2Part - rotateOffset;
            finalPos = new GcXyuPos(finalXy.X, finalXy.Y, (float)uPos);
            Log($"{partName}::最终部件机器人位置:{finalPos}");
            return true;
        }

        /// <summary>
        /// 移动产品底部对准产品取放料位置
        /// </summary>
        /// <param name="partName">部件名称</param>
        /// <param name="topPrResult">上相机PR结果</param>
        /// <param name="rbtTopPos">上相机PR机器人位置</param>
        /// <param name="btmPrResult">下相机PR结果</param>
        /// <param name="rbtBtmPos">下相机PR机器人位置</param>
        /// <param name="targetUPos">目标部件U轴位置</param>
        /// <param name="finalPos">输出最终位置</param>
        /// <returns></returns>
        public bool AlignDutBottomPlacePosition(string partName, GcPrResult topPrResult, GcPoint rbtTopPos, GcPrResult btmPrResult, GcXyuPos rbtBtmPos, double targetUPos, out GcXyuPos finalPos)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                finalPos = null;
                return false;
            }
            Log($"{partName}::目标位置上相机PR结果:{topPrResult}");
            Log($"{partName}::上相机机器人拍照位置:{rbtTopPos}");
            Log($"{partName}::下相机PR结果:{btmPrResult}");
            Log($"{partName}::下相机PR机器人位置:{rbtBtmPos}");
            Log($"{partName}::上相机与部件的偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //1,将目标位置中心和上相机画面中心代入矩阵Mat_TopCam2Robot计算目标像素与上相机画面中心的物理偏移
            GcPoint distance = CoordTrans_TopCam2Robot.GetTransformDistance(new GcPoint(topPrResult.X, topPrResult.Y), pTopCen);
            Log($"{partName}::目标像素与上相机画面中心的物理偏移:{distance}");
            //2,产品底部PR角度代入矩阵Mat_BotCam2TopCam通过向量及三角函数计算对应的上相机角度
            float topAngle = ConvertBottomAngleToTop(btmPrResult.Angle);
            Log($"{partName}::产品底部PR角度对应的上相机角度:{topAngle}");
            //3,部件U轴位置
            double uPos = targetUPos;
            Log($"{partName}::目标部件U轴位置:{uPos}");
            //4,当前底部PR位置的部件旋转中心
            GcPoint point_rbtRct2 = new GcPoint(rbtBtmPos.X, rbtBtmPos.Y) - PartCaliDataDict[partName].Point_rbtPart + PartCaliDataDict[partName].Point_rbtRct;
            Log($"{partName}::当前底部PR位置的部件旋转中心:{point_rbtRct2}");
            //5,底部PR结果代入矩阵Mat_BotCam2TopCam计算产品底部PR结果在上相机的像素位置
            GcPoint btm_top_result = CoordTrans_BottomCam2TopCam.PerspectiveTransform(new GcPoint(btmPrResult.X, btmPrResult.Y));
            Log($"{partName}::产品底部PR结果在上相机的像素位置:{btm_top_result}");
            //6,btm_top_result代入矩阵Mat_TopCam2Robot计算产品底部PR位置映射的机器人坐标
            GcPoint pointBtmRbt = CoordTrans_TopCam2Robot.GetTransformDistance(btm_top_result, pTopCen) + point_rbtTop2MarkCen;
            Log($"{partName}::产品底部PR位置映射的机器人坐标:{pointBtmRbt}");
            //7,通过部件旋转中心及产品底部PR位置映射的机器人坐标计算产品旋转半径Radius
            double radius = GeneralAlgo.GetDistance(point_rbtRct2, pointBtmRbt);
            Log($"{partName}::产品旋转半径Radius:{radius}");
            //8,部件旋转中心指向产品底部PR位置的物理坐标系角度
            double angle_Rct2DutCen = uPos + PartCaliDataDict[partName].Angle_Rct2p0;
            Log($"{partName}::部件旋转中心指向产品底部PR位置的物理坐标系角度:{angle_Rct2DutCen}");
            //9,以旋转半径Radius和物理坐标系角度代入三角函数计算旋转偏移
            GcPoint rotateOffset = GeneralAlgo.GetCirclePoint(radius, angle_Rct2DutCen);
            Log($"{partName}::旋转偏移:{rotateOffset}");
            //10,计算目标机器人位置
            GcPoint finalXy = rbtTopPos + distance + PartCaliDataDict[partName].Distance_Top2Part - rotateOffset;
            finalPos = new GcXyuPos(finalXy.X, finalXy.Y, (float)uPos);
            Log($"{partName}::最终部件机器人位置:{finalPos}");
            return true;
        }

        /// <summary>
        /// 移动产品底部对准下相机中心（角度为0度）
        /// </summary>
        /// <param name="partName">部件名称</param>
        /// <param name="btmPrResult">下相机PR结果</param>
        /// <param name="rbtBtmPos">下相机PR机器人位置</param>
        /// <param name="finalPos">输出最终位置</param>
        /// <returns></returns>
        public bool AlignDutBottomCcdCenPosition(string partName, GcPrResult btmPrResult, GcXyuPos rbtBtmPos, out GcXyuPos finalPos)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                finalPos = null;
                return false;
            }
            Log($"{partName}::下相机PR结果:{btmPrResult}");
            Log($"{partName}::下相机PR机器人位置:{rbtBtmPos}");
            Log($"{partName}::上相机与部件的偏移:{PartCaliDataDict[partName].Distance_Top2Part}");
            //1,计算上相机中心对准下相机中心时的机器人坐标
            GcPoint btm_cen_top_result = CoordTrans_BottomCam2TopCam.PerspectiveTransform(pBtmCen);
            Log($"{partName}::下相机中心在上相机的像素位置:{btm_cen_top_result}");
            GcPoint pointBtmCenRbt = CoordTrans_TopCam2Robot.GetTransformDistance(btm_cen_top_result, pTopCen) + point_rbtTop2MarkCen;
            Log($"{partName}::下相机中心映射的机器人坐标:{pointBtmCenRbt}");
            //2,部件U轴位置
            double targetBtmAngle = 0;
            double uPos = angleRatio_btm2rbt * (targetBtmAngle - btmPrResult.Angle) + rbtBtmPos.U;
            Log($"{partName}::目标部件U轴位置:{uPos}");
            //3,当前底部PR位置的部件旋转中心
            GcPoint point_rbtRct2 = new GcPoint(rbtBtmPos.X, rbtBtmPos.Y) - PartCaliDataDict[partName].Point_rbtPart + PartCaliDataDict[partName].Point_rbtRct;
            Log($"{partName}::当前底部PR位置的部件旋转中心:{point_rbtRct2}");
            //4,底部PR结果代入矩阵Mat_BotCam2TopCam计算产品底部PR结果在上相机的像素位置
            GcPoint btm_top_result = CoordTrans_BottomCam2TopCam.PerspectiveTransform(new GcPoint(btmPrResult.X, btmPrResult.Y));
            Log($"{partName}::产品底部PR结果在上相机的像素位置:{btm_top_result}");
            //5,btm_top_result代入矩阵Mat_TopCam2Robot计算产品底部PR位置映射的机器人坐标
            GcPoint pointBtmRbt = CoordTrans_TopCam2Robot.GetTransformDistance(btm_top_result, pTopCen) + point_rbtTop2MarkCen;
            Log($"{partName}::产品底部PR位置映射的机器人坐标:{pointBtmRbt}");
            //6,通过部件旋转中心及产品底部PR位置映射的机器人坐标计算产品旋转半径Radius
            double radius = GeneralAlgo.GetDistance(point_rbtRct2, pointBtmRbt);
            Log($"{partName}::产品旋转半径Radius:{radius}");
            //7,部件旋转中心指向产品底部PR位置的物理坐标系角度
            double angle_Rct2DutCen = uPos + PartCaliDataDict[partName].Angle_Rct2p0;
            Log($"{partName}::部件旋转中心指向产品底部PR位置的物理坐标系角度:{angle_Rct2DutCen}");
            //8,以旋转半径Radius和物理坐标系角度代入三角函数计算旋转偏移
            GcPoint rotateOffset = GeneralAlgo.GetCirclePoint(radius, angle_Rct2DutCen);
            Log($"{partName}::旋转偏移:{rotateOffset}");
            //9,计算目标机器人位置
            GcPoint finalXy = pointBtmCenRbt + PartCaliDataDict[partName].Distance_Top2Part - rotateOffset;
            finalPos = new GcXyuPos(finalXy.X, finalXy.Y, (float)uPos);
            Log($"{partName}::最终部件机器人位置:{finalPos}");
            return true;
        }

        /// <summary>
        /// 移动上相机源点到中心位置
        /// </summary>
        /// <param name="sourcePos">源点位置</param>
        /// <param name="moveDistance">运动距离</param>
        /// <returns></returns>
        public bool Align2TopCenter(GcPoint sourcePos, out GcPoint moveDistance)
        {
            return Align2TopPos(sourcePos, pTopCen, out moveDistance);
        }

        /// <summary>
        /// 移动上相机源点到目标点位置
        /// </summary>
        /// <param name="sourcePos">源点位置</param>
        /// <param name="targetPos">目标点位置</param>
        /// <param name="moveDistance">运动距离</param>
        /// <returns></returns>
        public bool Align2TopPos(GcPoint sourcePos, GcPoint targetPos, out GcPoint moveDistance)
        {
            moveDistance = CoordTrans_TopCam2Robot.GetTransformDistance(sourcePos, targetPos);
            return true;
        }

        /// <summary>
        /// 移动下相机源点到中心位置
        /// </summary>
        /// <param name="sourcePos">源点位置</param>
        /// <param name="moveDistance">运动距离</param>
        /// <returns></returns>
        public bool Align2BottomCenter(GcPoint sourcePos, out GcPoint moveDistance)
        {
            return Align2BottomPos(sourcePos, pBtmCen, out moveDistance);
        }

        /// <summary>
        /// 移动下相机源点到目标点位置
        /// </summary>
        /// <param name="sourcePos">源点位置</param>
        /// <param name="targetPos">目标点位置</param>
        /// <param name="moveDistance">运动距离</param>
        /// <returns></returns>
        public bool Align2BottomPos(GcPoint sourcePos, GcPoint targetPos, out GcPoint moveDistance)
        {
            GcPoint top_source = CoordTrans_BottomCam2TopCam.PerspectiveTransform(sourcePos);
            GcPoint top_target = CoordTrans_BottomCam2TopCam.PerspectiveTransform(targetPos);
            moveDistance = CoordTrans_TopCam2Robot.GetTransformDistance(top_target, top_source);
            return true;
        }

        /// <summary>
        /// 获取上相机中心与部件旋转中心偏移
        /// </summary>
        /// <param name="partName">部件名</param>
        /// <param name="distance">上相机中心与部件旋转中心偏移</param>
        /// <returns></returns>
        public bool GetDistanceFromTop2Part(string partName, out GcPoint distance)
        {
            distance = null;
            if (PartCaliDataDict.ContainsKey(partName) == false)
            {
                Log($"部件{partName}未注册到系统");
                return false;
            }
            distance = PartCaliDataDict[partName].Distance_Top2Part;
            Log($"{partName}::上相机中心与部件旋转中心偏移:{distance}");
            return true;
        }

        /// <summary>
        /// 注册部件
        /// </summary>
        /// <param name="partName">部件名称</param>
        public void RegisterPart(string partName)
        {
            if (PartCaliDataDict.ContainsKey(partName) == false)
                PartCaliDataDict.Add(partName, new PartCaliData());
        }

        /// <summary>
        /// 设置相机分辨率
        /// </summary>
        /// <param name="enumCam">相机类型</param>
        /// <param name="width">相机宽度</param>
        /// <param name="height">相机高度</param>
        /// <exception cref="NotImplementedException"></exception>
        public void SetCameraResolution(EnumCam enumCam, double width, double height)
        {
            switch (enumCam)
            {
                case EnumCam.TopCam:
                    pTopCen = new GcPoint(width / 2, height / 2);
                    Log($"上相机中心：{pTopCen}");
                    break;
                case EnumCam.BottomCam:
                    pBtmCen = new GcPoint(width / 2, height / 2);
                    Log($"下相机中心：{pBtmCen}");
                    break;
                default:
                    throw new NotImplementedException();
            }
        }

        /// <summary>
        /// 转换下相机角度到上相机角度
        /// </summary>
        /// <param name="bottomAngle">下相机角度</param>
        /// <returns></returns>
        private float ConvertBottomAngleToTop(float bottomAngle)
        {
            double radius = 100;
            GcPoint xyOffset = GeneralAlgo.GetCirclePoint(radius, bottomAngle);
            GcPoint bVecStart = pBtmCen;
            GcPoint bVecEnd = new GcPoint(bVecStart.X + xyOffset.X, bVecStart.Y - xyOffset.Y);
            GcPoint tVecStart = CoordTrans_BottomCam2TopCam.PerspectiveTransform(bVecStart);
            GcPoint tVecEnd = CoordTrans_BottomCam2TopCam.PerspectiveTransform(bVecEnd);
            float topAngle = (float)GeneralAlgo.GetImageAngleByPoint(tVecStart, tVecEnd);
            return topAngle;
        }

        /// <summary>
        /// 转换上相机角度为机器人物理坐标系角度
        /// </summary>
        /// <param name="topAngle">上相机角度</param>
        /// <returns></returns>
        public float ConvertTopAngleToRobot(float topAngle)
        {
            double radius = 100;
            GcPoint xyOffset = GeneralAlgo.GetCirclePoint(radius, topAngle);
            GcPoint bVecStart = pTopCen;
            GcPoint bVecEnd = new GcPoint(bVecStart.X + xyOffset.X, bVecStart.Y - xyOffset.Y);
            GcPoint tVecStart = CoordTrans_TopCam2Robot.GetTransformDistance(bVecStart, pTopCen);
            GcPoint tVecEnd = CoordTrans_TopCam2Robot.GetTransformDistance(bVecEnd, pTopCen);
            float rbtAngle = (float)GeneralAlgo.GetAngleByPoint(tVecStart, tVecEnd);
            return rbtAngle;
        }

        /// <summary>
        /// 转换下相机角度为机器人物理坐标系角度
        /// </summary>
        /// <param name="bottomAngle">下相机角度</param>
        /// <returns></returns>
        public float ConvertBottomAngleToRobot(float bottomAngle)
        {
            float topAngle = ConvertBottomAngleToTop(bottomAngle);
            float rbtAngle = ConvertTopAngleToRobot(topAngle);
            return rbtAngle;
        }

        /// <summary>
        /// 保存配置
        /// </summary>
        public void Save()
        {
            string content = JsonConvert.SerializeObject(this);
            File.WriteAllText(GetStoragePath(), content);
            this.CoordTrans_TopCam2Robot.Save(StationSystemName);
            this.CoordTrans_BottomCam2TopCam.Save(StationSystemName);
            this.CoordTrans_BottomCam2Robot.Save(StationSystemName);
        }

        /// <summary>
        /// 加载配置
        /// </summary>
        public void Load()
        {
            string filePath = GetStoragePath();
            if (File.Exists(filePath))
            {
                string content = File.ReadAllText(GetStoragePath());
                StandardPickPlace standardPickPlace = JsonConvert.DeserializeObject<StandardPickPlace>(content);
                this.pTopCen = standardPickPlace.pTopCen;
                this.pBtmCen = standardPickPlace.pBtmCen;
                this.point_rbtTop2MarkCen = standardPickPlace.point_rbtTop2MarkCen;
                this.angleRatio_top2btm = standardPickPlace.angleRatio_top2btm;
                this.angleRatio_btm2rbt = standardPickPlace.angleRatio_btm2rbt;
                this.angleRatio_top2rbt = standardPickPlace.angleRatio_top2rbt;
                this.PartCaliDataDict = standardPickPlace.PartCaliDataDict;
                this.CoordTrans_TopCam2Robot.Load(StationSystemName);
                this.CoordTrans_BottomCam2TopCam.Load(StationSystemName);
                this.CoordTrans_BottomCam2Robot.Load(StationSystemName);
            }
        }

        public enum EnumCoordTrans
        {
            TopCam2Robot,
            BottomCam2Robot,
            BottomCam2TopCam
        }

        public enum EnumTransformDirection
        {
            TopCam2Robot,
            BottomCam2Robot,
            BottomCam2TopCam,
            TopCam2BottomCam,
            Robot2TopCam,
            Robot2BottomCam
        }

        public enum EnumCam
        {
            TopCam,
            BottomCam
        }

        internal class PartCaliData
        {
            [JsonProperty]
            internal GcPoint Distance_Top2Part { get; set; }        //物理：上相机中心到部件旋转中心的距离

            [JsonProperty]
            internal GcPoint Point_rbtRct { get; set; }             //物理：部件旋转中心位置

            [JsonProperty]
            internal GcPoint Point_rbtPart { get; set; }            //物理：部件位置

            [JsonProperty]
            internal double Radius { get; set; }                  //物理：部件旋转半径

            [JsonProperty]
            internal double Angle_Rct2p0 { get; set; }            //物理：部件旋转中心指向U轴0°角度

            [JsonProperty]
            internal double Angle_Top0 { get; set; }              //像素：部件旋转中心指向U轴0°角度
        }

    }


}
