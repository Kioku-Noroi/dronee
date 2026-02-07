#include <iostream>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <algorithm> // Include for std::sort
using namespace std;

class Arena {
private:
    cv::Ptr<cv::aruco::Dictionary> getArucoDict(int dictId) {
        switch(dictId) {
            case 0: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
            case 1: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_100);
            case 2: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_50);
            case 3: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100);
            case 4: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_50);
            case 5: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_100);
            default: return cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
        }
    }

    cv::Mat preprocess_image(const cv::Mat& input) {
        cv::Mat processed;
        
        // Convert to grayscale if needed
        if (input.channels() == 3) {
            cv::cvtColor(input, processed, cv::COLOR_BGR2GRAY);
        } else {
            processed = input.clone();
        }

        // Apply bilateral filter to reduce noise while preserving edges
        cv::Mat denoised;
        cv::bilateralFilter(processed, denoised, 7, 50, 50);

        // Apply adaptive histogram equalization for better contrast
        cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
        cv::Mat enhanced;
        clahe->apply(denoised, enhanced);

        // Apply adaptive thresholding
        cv::Mat binary;
        cv::adaptiveThreshold(enhanced, binary, 255,
                              cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                              cv::THRESH_BINARY,
                              21, 1);

        // Morphological operations to clean up the image
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::Mat cleaned;
        cv::morphologyEx(binary, cleaned, cv::MORPH_CLOSE, kernel);
        cv::morphologyEx(cleaned, cleaned, cv::MORPH_OPEN, kernel);

        return cleaned;
    }

    bool try_detect_markers(const cv::Mat& image, cv::Ptr<cv::aruco::Dictionary> dict,
                          std::vector<int>& ids, std::vector<std::vector<cv::Point2f>>& corners) {
        cv::Ptr<cv::aruco::DetectorParameters> parameters = cv::aruco::DetectorParameters::create();
        
        // Adjust detection parameters for better results
        parameters->adaptiveThreshConstant = 7;
        parameters->adaptiveThreshWinSizeMin = 3;
        parameters->adaptiveThreshWinSizeMax = 23;
        parameters->adaptiveThreshWinSizeStep = 10;
        parameters->minMarkerPerimeterRate = 0.03;
        parameters->maxMarkerPerimeterRate = 0.4;
        parameters->polygonalApproxAccuracyRate = 0.05;
        parameters->minCornerDistanceRate = 0.05;
        parameters->minMarkerDistanceRate = 0.05;
        parameters->minDistanceToBorder = 3;

        cv::aruco::detectMarkers(image, dict, corners, ids, parameters);
        return !ids.empty();
    }

public:
    int width;
    int height;
    int obstacles;
    float total_area;
    std::string image_path;
    int detected_markers[4];
    
    Arena(const std::string & path) {
        width = 1000;
        height = 1000;
        obstacles = 0;
        total_area = 0;
        image_path = path;
        for(int i = 0; i < 4; i++) {
            detected_markers[i] = -1;
        }
    }

    bool detect_aruco_markers() {
        cv::Mat original = cv::imread(image_path);
        if(original.empty()) {
            std::cerr << "Error: Could not read image at " << image_path << std::endl;
            return false;
        }

        // Try detection with different preprocessing methods
        std::vector<cv::Mat> processed_images;
        
        // Original grayscale
        cv::Mat gray;
        cv::cvtColor(original, gray, cv::COLOR_BGR2GRAY);
        processed_images.push_back(gray);
        
        // Enhanced preprocessing
        processed_images.push_back(preprocess_image(original));
        
        // Additional processing with different threshold values
        cv::Mat thresh1, thresh2;
        cv::threshold(gray, thresh1, 0, 255, cv::THRESH_BINARY + cv::THRESH_OTSU);
        cv::adaptiveThreshold(gray, thresh2, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, 
                            cv::THRESH_BINARY, 21, 5);
        processed_images.push_back(thresh1);
        processed_images.push_back(thresh2);

        int best_detection = 0;
        std::vector<int> best_ids;
        std::vector<std::vector<cv::Point2f>> best_corners;

        // Try each dictionary with each processed image
        for(int dict_id = 0; dict_id < 6; dict_id++) {
            cv::Ptr<cv::aruco::Dictionary> dictionary = getArucoDict(dict_id);
            
            for(const cv::Mat& processed : processed_images) {
                std::vector<int> current_ids;
                std::vector<std::vector<cv::Point2f>> current_corners;
                
                if(try_detect_markers(processed, dictionary, current_ids, current_corners)) {
                    if(current_ids.size() > best_detection) {
                        best_detection = current_ids.size();
                        best_ids = current_ids;
                        best_corners = current_corners;
                    }
                }
            }
        }

        // If markers were detected, store them
        if(best_detection > 0) {
            // Sort the markers by their positions
            std::vector<std::tuple<int, cv::Point2f>> marker_positions;

            for(size_t i = 0; i < best_ids.size(); i++) {
                // Calculate the center of the marker
                cv::Point2f center = (best_corners[i][0] + best_corners[i][2]) * 0.5; // Using bottom right and top left points
                marker_positions.push_back({best_ids[i], center});
            }

            // Sort markers based on their position: bottom right, bottom left, top right, top left
            std::sort(marker_positions.begin(), marker_positions.end(), [](const auto& a, const auto& b) {
                return std::tie(std::get<1>(a).y, std::get<1>(a).x) > std::tie(std::get<1>(b).y, std::get<1>(b).x);
            });

            // Rearranging IDs to: bottom right, bottom left, top right, top left
            for (size_t i = 0; i < marker_positions.size(); i++) {
                detected_markers[i] = std::get<0>(marker_positions[i]);
            }

            // Optional: Draw detected markers on the image for debugging
            cv::Mat output = original.clone();
            cv::aruco::drawDetectedMarkers(output, best_corners, best_ids);
            cv::imwrite("detected_markers.jpg", output);
            
            return true;
        }
        
        return false;
    }

    void text_file() {
        std::ofstream file("obstacles.txt");
        if (file.is_open()) {
            file << "Aruco ID: [";
            for (int i = 0; i < 4; ++i) {
                if(detected_markers[i] != -1) {
                    file << detected_markers[i];
                    if (i < 3 && detected_markers[i+1] != -1) {
                        file << ", "; 
                    }
                }
            }
            file << "]";
            file << "\nObstacles: " << obstacles << "\n";
            file << "Area: " << total_area << "\n";
            file.close();
        } else {
            cerr << "Failed to open file for writing.\n";
        }
    }

    // Debug method to save processed images
    void save_debug_images() {
        cv::Mat original = cv::imread(image_path);
        if(original.empty()) return;

        cv::Mat processed = preprocess_image(original);
        cv::imwrite("debug_processed.jpg", processed);
        
        cv::Mat gray;
        cv::cvtColor(original, gray, cv::COLOR_BGR2GRAY);
        cv::imwrite("debug_gray.jpg", gray);
        
        cv::Mat thresh;
        cv::adaptiveThreshold(gray, thresh, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, 
                            cv::THRESH_BINARY, 21, 5);
        cv::imwrite("debug_threshold.jpg", thresh);
    }
};

int main(int argc, char* argv[]) {
    if(argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <command> <image_path>" << std::endl;
        return 1;
    }

    std::string image_path = argv[2];
    Arena arena(image_path);
    
    // Save debug images to help with troubleshooting
    arena.save_debug_images();
    
    // Detect ArUco markers
    if(!arena.detect_aruco_markers()) {
        std::cout << "No ArUco markers detected in the image." << std::endl;
    } else {
        std::cout << "Detected markers: ";
        for(int i = 0; i < 4; i++) {
            if(arena.detected_markers[i] != -1) {
                std::cout << arena.detected_markers[i] << " ";
            }
        }
        std::cout << std::endl;
    }
    
    arena.text_file();
    return 0;
}
