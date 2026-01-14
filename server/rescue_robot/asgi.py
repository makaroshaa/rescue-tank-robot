"""
ASGI config for rescue_robot project.
Supports WebSocket connections for real-time robot control.
"""

import os

from channels.routing import ProtocolTypeRouter, URLRouter
from django.core.asgi import get_asgi_application

os.environ.setdefault('DJANGO_SETTINGS_MODULE', 'rescue_robot.settings')

django_asgi_app = get_asgi_application()

from rescue_robot.control.routing import websocket_urlpatterns

application = ProtocolTypeRouter({
    'http': django_asgi_app,
    'websocket': URLRouter(websocket_urlpatterns),
})
