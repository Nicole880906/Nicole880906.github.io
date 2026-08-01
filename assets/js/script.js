"use strict";

// element toggle function
const elementToggleFunc = function (elem) {
  elem.classList.toggle("active");
};

// sidebar variables
const sidebar = document.querySelector("[data-sidebar]");
const sidebarBtn = document.querySelector("[data-sidebar-btn]");

// sidebar toggle functionality for mobile
sidebarBtn.addEventListener("click", function () {
  elementToggleFunc(sidebar);
});

// testimonials variables
const testimonialsItem = document.querySelectorAll("[data-testimonials-item]");
const modalContainer = document.querySelector("[data-modal-container]");
const modalCloseBtn = document.querySelector("[data-modal-close-btn]");
const overlay = document.querySelector("[data-overlay]");

// modal variable
const modalImg = document.querySelector("[data-modal-img]");
const modalTitle = document.querySelector("[data-modal-title]");
const modalText = document.querySelector("[data-modal-text]");

// modal toggle function
const testimonialsModalFunc = function () {
  modalContainer.classList.toggle("active");
  overlay.classList.toggle("active");
};

// add click event to all modal items
for (let i = 0; i < testimonialsItem.length; i++) {
  testimonialsItem[i].addEventListener("click", function () {
    modalImg.src = this.querySelector("[data-testimonials-avatar]").src;
    modalImg.alt = this.querySelector("[data-testimonials-avatar]").alt;
    modalTitle.innerHTML = this.querySelector(
      "[data-testimonials-title]",
    ).innerHTML;
    modalText.innerHTML = this.querySelector(
      "[data-testimonials-text]",
    ).innerHTML;

    testimonialsModalFunc();
  });
}

// add click event to modal close button
modalCloseBtn.addEventListener("click", testimonialsModalFunc);
overlay.addEventListener("click", testimonialsModalFunc);

// custom select variables
const select = document.querySelector("[data-select]");
const selectItems = document.querySelectorAll("[data-select-item]");
const selectValue = document.querySelector("[data-selecct-value]");
const filterBtn = document.querySelectorAll("[data-filter-btn]");

select.addEventListener("click", function () {
  elementToggleFunc(this);
});

// add event in all select items
for (let i = 0; i < selectItems.length; i++) {
  selectItems[i].addEventListener("click", function () {
    let selectedValue = this.innerText.toLowerCase();
    selectValue.innerText = this.innerText;
    elementToggleFunc(select);
    filterFunc(selectedValue);
  });
}

// filter variables
const filterItems = document.querySelectorAll("[data-filter-item]");

const filterFunc = function (selectedValue) {
  for (let i = 0; i < filterItems.length; i++) {
    if (selectedValue === "all") {
      filterItems[i].classList.add("active");
    } else if (selectedValue === filterItems[i].dataset.category) {
      filterItems[i].classList.add("active");
    } else {
      filterItems[i].classList.remove("active");
    }
  }
};

// add event in all filter button items for large screen
let lastClickedBtn = filterBtn[0];

for (let i = 0; i < filterBtn.length; i++) {
  filterBtn[i].addEventListener("click", function () {
    let selectedValue = this.innerText.toLowerCase();
    selectValue.innerText = this.innerText;
    filterFunc(selectedValue);

    lastClickedBtn.classList.remove("active");
    this.classList.add("active");
    lastClickedBtn = this;
  });
}

// project details modal
const projectDescriptions = {
  "3D Diffusion Policy for Surgical Robotics":
    "A 3D imitation-learning system for performing tissue retraction and peg-transfer tasks with a da Vinci Research Kit. The pipeline reconstructs surgical demonstrations as point clouds and object-flow trajectories, then uses a hierarchical diffusion framework to predict future object motion and generate robot end-effector actions.",

  "Conditional Diffusion for Robot Path Planning":
    "A learning-based path planner that uses a conditional denoising diffusion model to generate collision-free trajectories on 2D occupancy maps. A U-Net converts an occupancy grid with start and goal heatmaps into a probabilistic path mask, which is thresholded, skeletonized, and transformed into executable waypoints for comparison with A* planning.",

  "Visual-Inertial SLAM":
    "An Extended Kalman Filter–based SLAM system that fuses IMU motion measurements with stereo-camera observations to estimate robot poses and map visual landmarks. The IMU provides continuous state prediction, while stereo reprojection updates correct accumulated drift and improve trajectory consistency across diverse simulated environments.",

  "LiDAR-Based SLAM":
    "A complete 2D SLAM pipeline for a differential-drive robot that combines wheel-encoder and IMU odometry with LiDAR scan matching. Iterative Closest Point refines relative poses, while GTSAM pose-graph optimization and loop-closure constraints reduce drift and produce more globally consistent occupancy-grid maps.",

  "Weighted A* Path Planning":
    "A real-time 3D path-planning system that uses weighted A* search and 26-connected motion primitives to efficiently navigate obstacle-filled environments. The planner supports dynamic goal updates and replanning, reducing node expansion while generating collision-free paths within strict computation-time limits.",

  "youBot Pick and Place":
    "An autonomous pick-and-place system developed for a KUKA youBot in MATLAB and CoppeliaSim. The project coordinates the omnidirectional mobile base, five-degree-of-freedom robotic arm, and gripper using multi-stage trajectory generation and feedforward-plus-PI task-space control.",

  "Model Predictive Control and Policy Iteration":
    "A comparative control project for differential-drive robot navigation and obstacle avoidance. Constrained Explicit Control uses online optimization through CasADi and IPOPT, while Generalized Policy Iteration learns an offline state-action policy that enables substantially faster online control with strong trajectory-tracking performance.",

  "WGAN-GP Artistic Image Generation":
    "A PyTorch implementation of a Wasserstein GAN with Gradient Penalty trained on the WikiArt dataset to generate original 64 × 64 artistic images. The project uses Wasserstein loss and gradient regularization to improve training stability, reduce mode collapse, and evaluate generated images using FID and Inception Score.",

  "Generative X-Ray Synthesis":
    "A deep generative modeling project that learns the visual distribution of medical X-ray images and produces realistic synthetic samples. The project explores generative neural networks for medical-image synthesis, with potential applications in dataset augmentation, visualization, and representation learning.",

  "Dynamic GCN for EEG Seizure Detection":
    "An EEG seizure-detection framework that models electrodes as nodes in a time-varying graph. Dynamic graph neural networks capture evolving spatial and temporal relationships among EEG channels, allowing the model to identify connectivity patterns associated with seizure activity.",
};

const projectOpenButtons = document.querySelectorAll("[data-project-open]");
const projectModal = document.querySelector("[data-project-modal]");
const projectModalCloseButtons = document.querySelectorAll(
  "[data-project-modal-close]",
);
const projectModalImage = document.querySelector("[data-project-modal-image]");
const projectModalCategory = document.querySelector(
  "[data-project-modal-category]",
);
const projectModalTitle = document.querySelector("[data-project-modal-title]");
const projectModalDescription = document.querySelector(
  "[data-project-modal-description]",
);
const projectModalRepository = document.querySelector(
  "[data-project-modal-repository]",
);
let lastFocusedProject = null;

const closeProjectModal = function () {
  projectModal.classList.remove("active");
  projectModal.setAttribute("aria-hidden", "true");
  document.body.classList.remove("project-modal-open");

  if (lastFocusedProject) {
    lastFocusedProject.focus();
  }
};

for (let i = 0; i < projectOpenButtons.length; i++) {
  projectOpenButtons[i].addEventListener("click", function (event) {
    event.preventDefault();

    const projectItem = this.closest(".project-item");
    const title = projectItem
      .querySelector(".project-title")
      .textContent.trim();
    const category = projectItem
      .querySelector(".project-category")
      .textContent.trim();
    const image = projectItem.querySelector(".project-img img");

    projectModalTitle.textContent = title;
    projectModalCategory.textContent = category;
    projectModalDescription.textContent =
      projectDescriptions[title] ||
      "Explore the design, implementation, and results of this robotics project.";
    projectModalImage.src = image.src;
    projectModalImage.alt = `${title} demo`;
    projectModalRepository.href =
      projectItem.dataset.repository || "https://github.com/Nicole880906";

    lastFocusedProject = this;
    projectModal.classList.add("active");
    projectModal.setAttribute("aria-hidden", "false");
    document.body.classList.add("project-modal-open");
    projectModal.querySelector(".project-modal-close").focus();
  });
}

for (let i = 0; i < projectModalCloseButtons.length; i++) {
  projectModalCloseButtons[i].addEventListener("click", closeProjectModal);
}

document.addEventListener("keydown", function (event) {
  if (event.key === "Escape" && projectModal.classList.contains("active")) {
    closeProjectModal();
  }
});

// contact form variables
const form = document.querySelector("[data-form]");
const formInputs = document.querySelectorAll("[data-form-input]");
const formBtn = document.querySelector("[data-form-btn]");

// add event to all form input field
for (let i = 0; i < formInputs.length; i++) {
  formInputs[i].addEventListener("input", function () {
    // check form validation
    if (form.checkValidity()) {
      formBtn.removeAttribute("disabled");
    } else {
      formBtn.setAttribute("disabled", "");
    }
  });
}

// page navigation variables
const navigationLinks = document.querySelectorAll("[data-nav-link]");
const pages = document.querySelectorAll("[data-page]");

// add event to all nav link
for (let i = 0; i < navigationLinks.length; i++) {
  navigationLinks[i].addEventListener("click", function () {
    for (let i = 0; i < pages.length; i++) {
      if (this.innerHTML.toLowerCase() === pages[i].dataset.page) {
        pages[i].classList.add("active");
        navigationLinks[i].classList.add("active");
        window.scrollTo(0, 0);
      } else {
        pages[i].classList.remove("active");
        navigationLinks[i].classList.remove("active");
      }
    }
  });
}
