package com.qianrushi.smartdrive

import android.content.Context
import android.content.Intent
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.os.Bundle
import android.provider.Settings
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.result.contract.ActivityResultContracts
import androidx.activity.compose.setContent
import com.qianrushi.smartdrive.logging.initializeDriveLogStorage

class MainActivity : ComponentActivity() {
    private val controller by lazy { SmartDriveController() }
    private val wifiSettingsLauncher = registerForActivityResult(
        ActivityResultContracts.StartActivityForResult(),
    ) {
        bindWifiAndRefresh()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        initializeDriveLogStorage(applicationContext)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContent {
            App(
                controller = controller,
                onOpenWifiSettings = ::openWifiSettings,
                onRefreshNetwork = ::bindWifiAndRefresh,
            )
        }
    }

    override fun onStart() {
        super.onStart()
        bindToCurrentWifi()
        controller.start()
    }

    override fun onStop() {
        controller.stop()
        super.onStop()
    }

    override fun onDestroy() {
        controller.dispose()
        super.onDestroy()
    }

    private fun openWifiSettings() {
        val action = if (android.os.Build.VERSION.SDK_INT >= android.os.Build.VERSION_CODES.Q) {
            Settings.Panel.ACTION_WIFI
        } else {
            Settings.ACTION_WIFI_SETTINGS
        }
        val opened = runCatching {
            wifiSettingsLauncher.launch(Intent(action))
        }.recoverCatching {
            wifiSettingsLauncher.launch(Intent(Settings.ACTION_WIRELESS_SETTINGS))
        }.isSuccess
        if (!opened) controller.notifyWifiSelectionFailed()
    }

    private fun bindToCurrentWifi(): Boolean {
        return runCatching {
            val connectivity = getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
            val wifiNetwork = connectivity.allNetworks.firstOrNull { network ->
                connectivity.getNetworkCapabilities(network)
                    ?.hasTransport(NetworkCapabilities.TRANSPORT_WIFI) == true
            }
            wifiNetwork != null && connectivity.bindProcessToNetwork(wifiNetwork)
        }.getOrDefault(false)
    }

    private fun bindWifiAndRefresh(attemptsRemaining: Int = 12) {
        if (bindToCurrentWifi() || attemptsRemaining <= 1) {
            controller.refreshNetwork()
            return
        }
        window.decorView.postDelayed(
            { bindWifiAndRefresh(attemptsRemaining - 1) },
            250,
        )
    }
}
