"""
API URL Configuration for Rescue Tank Robot.
"""
from django.urls import path
from . import views

urlpatterns = [
    # Robot status and control
    path('status/', views.RobotStatusView.as_view(), name='robot-status'),
    path('command/', views.RobotCommandView.as_view(), name='robot-command'),

    # Vision processing
    path('vision/process/', views.VisionProcessView.as_view(), name='vision-process'),
    path('vision/debris/', views.DebrisDetectionView.as_view(), name='debris-detection'),
    path('vision/thermal/', views.ThermalAnalysisView.as_view(), name='thermal-analysis'),

    # Arm control
    path('arm/move/', views.ArmMoveView.as_view(), name='arm-move'),
    path('arm/grab/', views.ArmGrabView.as_view(), name='arm-grab'),
    path('arm/home/', views.ArmHomeView.as_view(), name='arm-home'),

    # Tank movement
    path('tank/move/', views.TankMoveView.as_view(), name='tank-move'),
    path('tank/stop/', views.TankStopView.as_view(), name='tank-stop'),

    # Endoscope
    path('endoscope/deploy/', views.EndoscopeDeployView.as_view(), name='endoscope-deploy'),
    path('endoscope/retract/', views.EndoscopeRetractView.as_view(), name='endoscope-retract'),
    path('endoscope/scan/', views.EndoscopeScanView.as_view(), name='endoscope-scan'),

    # Mission control
    path('mission/start/', views.MissionStartView.as_view(), name='mission-start'),
    path('mission/stop/', views.MissionStopView.as_view(), name='mission-stop'),
    path('mission/auto/', views.AutoMissionView.as_view(), name='auto-mission'),
]
