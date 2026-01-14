"""
URL configuration for Rescue Tank Robot.
"""
from django.contrib import admin
from django.urls import path, include

urlpatterns = [
    path('admin/', admin.site.urls),
    path('api/', include('rescue_robot.api.urls')),
    path('control/', include('rescue_robot.control.urls')),
]
