"""
WSGI config for rescue_robot project.
"""

import os

from django.core.wsgi import get_wsgi_application

os.environ.setdefault('DJANGO_SETTINGS_MODULE', 'rescue_robot.settings')

application = get_wsgi_application()
