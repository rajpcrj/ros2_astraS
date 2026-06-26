#pragma once
#include "d2cSwapper.h"
#include "ObCommon.h"

class AstraD2C :public d2cSwapper
{
public:
	AstraD2C();
	virtual ~AstraD2C();

	
	int CameraInit(int d2cType);

		int SetD2CType(int decType);

		int CameraUnInit(void);

	
	int GetStreamData(cv::Mat &cv_rgb, cv::Mat &cv_depth);

	
	int StreamStop(void);

	
	int GetCameraParam(OBCameraParams &cameraParam);

	int GetCameraResolution(int &nImageWidth, int &nImageHeight);
	int GetSoftCameraResolution(int &nImageWidth, int &nImageHeight);


	uint16_t GetDevicePid(void);

	// Resolution control (see d2cSwapper base for contract).
	int ListSupportedModes(void) override;
	int SetColorResolution(int width, int height) override;
	int SetDepthResolution(int width, int height) override;

	// Map a printed mode INDEX (as shown by ListSupportedModes) to its
	// width/height. isColor=true -> COLOR sensor, false -> DEPTH sensor.
	// Returns CAMERA_STATUS_SUCCESS on success.
	int GetModeResolutionByIndex(bool isColor, int index, int &width, int &height) override;

	// Number of supported video modes for the COLOR/DEPTH sensor (<0 on fail).
	int GetModeCount(bool isColor) override;

private:

	/**** start depth swapper ****/
	int DepthInit(void);
	int DepthUnInit();

	int Depthstart(int width, int height);
	int Depthstop();
	int WaitDepthStream(VideoFrameRef &frame);
	void CalcDepthHist(VideoFrameRef& frame);
	bool IsLunaDevice(void);

	//depth data
	Device m_device;

	VideoStream m_depthStream;
	//openni::VideoFrameRef m_depthFrame;
	bool m_bDepthInit;
	bool m_bDepthStart;

	bool m_bDepStreamCreate;


	float* m_histogram;
	int m_ImageWidth;
	int m_ImageHeight;

	// User-requested capture resolutions. 0 = "use device default".
	// Depth defaults flow through GetCameraResolution(); these override them.
	int m_ReqColorWidth;
	int m_ReqColorHeight;
	int m_ReqDepthWidth;
	int m_ReqDepthHeight;

	/***end depth swapper********/

	/****start color swapper****/
	int ColorStart(int width, int height);
	int ColorStop();
	int WaitColorStream(VideoFrameRef &frame);

	VideoStream m_ColorStream;
	//openni::VideoFrameRef m_ColorFrame;
	bool m_bColorStart;
	bool m_bColorStreamCreate;
	/***end color swapper ******/

private:

	
};

