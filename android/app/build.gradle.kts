import java.util.Properties

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

// Release signing. Android only installs an update over an existing app if both are signed with
// the SAME key, so the key must never change (and must never be lost).
//  - locally: android/keystore.properties + android/release.jks (both git-ignored);
//  - in CI: environment variables filled from GitHub secrets (see .github/workflows/ci.yml).
// Without either, the release APK falls back to the debug key (fine for a quick personal build).
val keystoreProps = Properties().apply {
    val f = rootProject.file("keystore.properties")
    if (f.exists()) f.inputStream().use { load(it) }
}
fun signingValue(prop: String, env: String): String? =
    keystoreProps.getProperty(prop) ?: System.getenv(env)?.takeIf { it.isNotEmpty() }

val releaseStoreFile = signingValue("storeFile", "SIGNING_STORE_FILE")

android {
    namespace = "fr.seatalk.pilote"
    compileSdk = 34

    defaultConfig {
        applicationId = "fr.seatalk.pilote"
        minSdk = 26          // Android 8
        targetSdk = 34
        // Must increase for every published update: CI passes the run number.
        versionCode = (System.getenv("VERSION_CODE") ?: "1").toInt()
        versionName = System.getenv("VERSION_NAME") ?: "dev"
    }

    signingConfigs {
        create("release") {
            if (releaseStoreFile != null) {
                storeFile = rootProject.file(releaseStoreFile)
                storePassword = signingValue("storePassword", "SIGNING_STORE_PASSWORD")
                keyAlias = signingValue("keyAlias", "SIGNING_KEY_ALIAS")
                keyPassword = signingValue("keyPassword", "SIGNING_KEY_PASSWORD")
            }
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            signingConfig = if (releaseStoreFile != null) {
                signingConfigs.getByName("release")
            } else {
                signingConfigs.getByName("debug")
            }
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }
    kotlinOptions {
        jvmTarget = "17"
    }
}

// Output file name: SeaTalkPilot-release.apk
base {
    archivesName.set("SeaTalkPilot")
}

dependencies {
    testImplementation("junit:junit:4.13.2")
}
