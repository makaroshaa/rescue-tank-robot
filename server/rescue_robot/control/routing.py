"""
WebSocket routing for real-time robot control.
"""
from django.urls import path
from . import consumers

websocket_urlpatterns = [
    path('ws/robot/', consumers.RobotControlConsumer.as_asgi()),
    path('ws/video/', consumers.VideoStreamConsumer.as_asgi()),
    path('ws/thermal/', consumers.ThermalStreamConsumer.as_asgi()),
]
